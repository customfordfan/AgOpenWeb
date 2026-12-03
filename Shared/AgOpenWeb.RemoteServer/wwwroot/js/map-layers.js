// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Satellite tiles, coverage, tool footprint, light bar and steer bar.

// ---- satellite tile underlay (drawing a boundary on the map) ----
// A slippy-map of keyless Bing aerial tiles drawn world-positioned under the field, so
// the existing pan/zoom frames it and the s2w tap primitive draws the boundary on it.
// Tiles are proxied through the host (/sattile/<quadkey>) to avoid CORS taint. Flat-earth
// E/N↔lat/lon around the field origin is sub-metre accurate at field scale (the saved
// imagery uses the host's precise LocalPlane); good enough to draw against.
const MPD_LAT = 111320; // metres per degree latitude (flat-earth)
function mpdLon() { return MPD_LAT * Math.cos(originLat * Math.PI / 180); }
function enToLon(e) { return originLon + e / mpdLon(); }
function enToLat(n) { return originLat + n / MPD_LAT; }
function lonToE(lon) { return (lon - originLon) * mpdLon(); }
function latToN(lat) { return (lat - originLat) * MPD_LAT; }
function lonToTileX(lon, z) { return Math.floor((lon + 180) / 360 * (1 << z)); }
function latToTileY(lat, z) {
  const r = lat * Math.PI / 180;
  return Math.floor((1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2 * (1 << z));
}
function tileXToLon(x, z) { return x / (1 << z) * 360 - 180; }
function tileYToLat(y, z) {
  const n = Math.PI - 2 * Math.PI * y / (1 << z);
  return 180 / Math.PI * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)));
}
function tileQuadkey(x, y, z) {
  let qk = '';
  for (let i = z; i > 0; i--) {
    let d = 0; const m = 1 << (i - 1);
    if (x & m) d += 1;
    if (y & m) d += 2;
    qk += d;
  }
  return qk;
}
// Pick the Bing zoom whose ground resolution ≈ the screen resolution (1 tile px ≈ 1 css px).
function satZoom() {
  const z = Math.log2(156543.03392 * Math.cos(originLat * Math.PI / 180) * pxPerM);
  return Math.max(2, Math.min(20, Math.round(z)));
}
// Bing has no tiles past its coverage (rural areas often stop at z19 or below); the host
// answers 404 for those and the tile is drawn from its nearest ancestor instead. A failed
// fetch (502, no network) is asked again after SAT_RETRY_MS.
const SAT_FILL_LEVELS = 6, SAT_RETRY_MS = 15000;
const satTiles = new Map(); // "z/x/y" → { img, url, skImg, none, retryAt }
function loadSatTile(t, x, y, z) {
  const retry = () => { t.retryAt = performance.now() + SAT_RETRY_MS; };
  t.retryAt = 0;
  fetch('/sattile/' + tileQuadkey(x, y, z))
    .then(r => {
      if (r.status === 404) { t.none = true; return null; }
      if (!r.ok) throw new Error('HTTP ' + r.status);
      return r.blob();
    })
    .then(b => {
      if (!b) return;
      const im = new Image();
      im.onload = () => { t.img = im; };
      im.onerror = () => { URL.revokeObjectURL(im.src); retry(); };
      im.src = t.url = URL.createObjectURL(b);
    })
    .catch(retry);
}
function getSatTile(x, y, z) {
  const key = z + '/' + x + '/' + y;
  let t = satTiles.get(key);
  if (!t) {
    t = { img: null, url: null, skImg: null, none: false, retryAt: 0 };
    satTiles.set(key, t);
    loadSatTile(t, x, y, z);
    if (satTiles.size > 500) {
      const k = satTiles.keys().next().value, ev = satTiles.get(k);
      if (ev.skImg) ev.skImg.delete();
      if (ev.url) URL.revokeObjectURL(ev.url);
      satTiles.delete(k);
    }
  } else if (t.retryAt && performance.now() >= t.retryAt) loadSatTile(t, x, y, z);
  if (t.img && !t.skImg) {
    t.skImg = CK.MakeImageFromCanvasImageSource(t.img);
    URL.revokeObjectURL(t.url); t.url = null; t.img = null;
  }
  return t;
}
function drawSatTileSk(canvas, img, tx, ty, z) {
  const eW = lonToE(tileXToLon(tx, z)), eE = lonToE(tileXToLon(tx + 1, z));
  const nN = latToN(tileYToLat(ty, z)), nS = latToN(tileYToLat(ty + 1, z));
  drawImageWorldSk(canvas, img, eW, nS, eE, nN, CK.FilterMode.Linear);
}
function drawSatelliteSk(canvas) {
  if (!satEnabled || (!originLat && !originLon)) return;
  const z = satZoom();
  let halfW = (vw / 2) / pxPerM, halfH = (vh / 2) / pxPerM;
  halfW = Math.max(halfW, 50); halfH = Math.max(halfH, 50);
  if (mapRotation !== 0) { const d = Math.hypot(halfW, halfH); halfW = d; halfH = d; }
  // Visible E/N → lat/lon corners → tile range.
  const lonW = enToLon(camE - halfW), lonE = enToLon(camE + halfW);
  const latN = enToLat(camN + halfH), latS = enToLat(camN - halfH);
  const xMin = lonToTileX(lonW, z), xMax = lonToTileX(lonE, z);
  const yMin = latToTileY(latN, z), yMax = latToTileY(latS, z); // y grows southward
  if ((xMax - xMin) > 40 || (yMax - yMin) > 40 || xMax < xMin || yMax < yMin) return; // sanity
  // A tile not drawn yet shows its nearest loaded ancestor, each drawn once and under
  // the loaded tiles. Ancestors are only fetched for a tile Bing has none of; while a
  // tile loads, whatever is already cached stands in.
  const fill = new Map(), ready = [];
  for (let tx = xMin; tx <= xMax; tx++) for (let ty = yMin; ty <= yMax; ty++) {
    const t = getSatTile(tx, ty, z);
    if (t.skImg) { ready.push([t.skImg, tx, ty]); continue; }
    for (let up = 1; up <= SAT_FILL_LEVELS && z - up >= 1; up++) {
      const px = tx >> up, py = ty >> up, pz = z - up, key = pz + '/' + px + '/' + py;
      const p = t.none ? getSatTile(px, py, pz) : satTiles.get(key);
      if (p && p.skImg) { fill.set(key, [p.skImg, px, py, pz]); break; }
      if (t.none && !p.none) break; // still loading
    }
  }
  [...fill.values()].sort((a, b) => a[3] - b[3])
    .forEach(([img, px, py, pz]) => drawSatTileSk(canvas, img, px, py, pz));
  for (const [img, tx, ty] of ready) drawSatTileSk(canvas, img, tx, ty, z);
}
// Coverage offscreen → SkImage, re-snapshotted only when the cell grid changed
// (cov.dirty). The world blit uses Linear (bilinear) sampling so the cell-grid edge
// reads smooth instead of stair-stepped; see the blit call below for the mip-free
// rationale. The snapshot lives on the cov object so a new coverage-init naturally
// starts with a fresh (null) image.
// Fallback-path throttle (2D canvas → full re-upload): cap the expensive whole-texture
// rebuild at ~4 Hz. The GPU render-target path below has no such cost.
const COV_REBUILD_MS = 250;
// Build a fresh coverage grid for a CoverageInit. Primary: a persistent GPU render target (new
// cells drawn straight onto it, snapshotted via texture copy-on-write — no whole-texture
// re-upload). Fallback: an offscreen 2D canvas + throttled re-upload if the target can't be made.
function makeCovGrid(init) {
  const w = init.width, h = init.height;
  let surface = null;
  if (CK && grCtx) { try { surface = CK.MakeRenderTarget(grCtx, w, h); } catch (e) { surface = null; } }
  let canvas = null, cctx = null, covPaint = null;
  if (surface) {
    surface.getCanvas().clear(CK.TRANSPARENT);
    covPaint = makeCovPaint();
  } else {
    canvas = document.createElement('canvas'); canvas.width = w; canvas.height = h; cctx = canvas.getContext('2d');
  }
  return {
    cellSize: init.cellSize, originE: init.originE, originN: init.originN,
    width: w, height: h, surface, covPaint, pending: [],
    canvas, cctx, dirty: true, skImg: null, lastBuild: 0,
  };
}
function makeCovPaint() {
  const p = new CK.Paint(); p.setStyle(CK.PaintStyle.Fill); p.setAntiAlias(false);
  // Src (replace), not SrcOver: cells carry a coverage-fraction alpha (edge cells < 1), and a
  // cell is re-emitted with rising alpha as it fills — replace sets the exact value each time;
  // SrcOver would blend re-draws and creep edges toward opaque.
  p.setBlendMode(CK.BlendMode.Src);
  return p;
}
// A page that loads with a job open gets its coverage before CanvasKit is ready, so the grid
// is built on the 2D fallback and would stay there. Once the GPU context exists, copy it onto
// a render target (once) and carry on with the GPU path. Both paths flip y the same way
// (row 0 = highest northing), so the copy lines up as is.
function upgradeCovToGpu() {
  if (!cov || cov.surface || !cov.canvas || !CK || !grCtx) return;
  let surface = null;
  try { surface = CK.MakeRenderTarget(grCtx, cov.width, cov.height); } catch (e) { surface = null; }
  if (!surface) return; // bigger than a texture: stays on the 2D path
  const sk = surface.getCanvas();
  sk.clear(CK.TRANSPARENT);
  const img = CK.MakeImageFromCanvasImageSource(cov.canvas);
  if (img) { sk.drawImageOptions(img, 0, 0, CK.FilterMode.Nearest, CK.MipmapMode.None, null); img.delete(); }
  surface.flush();
  if (cov.skImg) cov.skImg.delete();
  cov.surface = surface; cov.covPaint = makeCovPaint();
  cov.canvas = null; cov.cctx = null; cov.skImg = null; cov.dirty = true;
}

// Re-anchor existing coverage into a grown grid (bounds expansion, SAME cell size). The old
// painted surface is copied into the new, larger surface at the integer cell offset between the
// grids — exact, because the host shifts the grid by a whole number of cells — accounting for the
// render y-flip (surface row 0 = highest northing). Not-yet-rasterized delta batches are shifted
// into the new coords too. Nothing is re-sent by the host; the newly-added ground is empty.
function reanchorCoverage(init) {
  const cs = init.cellSize;
  const oldCov = cov;
  const offX = Math.round((oldCov.originE - init.originE) / cs);
  const offY = Math.round((oldCov.originN - init.originN) / cs);
  const nc = makeCovGrid(init);
  const destX = offX;
  const destY = (nc.height - oldCov.height) - offY; // y-flip: old image sits (maxN growth) below the top

  if (oldCov.surface && nc.surface) {
    oldCov.surface.flush();
    const img = oldCov.surface.makeImageSnapshot();
    // Nearest + integer offset = exact pixel copy (no resample).
    nc.surface.getCanvas().drawImageOptions(img, destX, destY, CK.FilterMode.Nearest, CK.MipmapMode.None, null);
    img.delete();
    nc.surface.flush();
  } else if (oldCov.canvas && nc.canvas) {
    nc.cctx.drawImage(oldCov.canvas, destX, destY);
  }
  // else: render-target mode changed across the grow (rare) — old coverage isn't carried; deltas
  // repaint going forward and the next full reload/reconnect reseeds. No crash, no misplacement.
  nc.dirty = true;

  // Carry queued (not-yet-drained) delta batches, shifted into the new grid coords.
  for (const b of oldCov.pending) {
    const c = b.cells;
    for (let i = 0; i + 2 < c.length; i += 3) { c[i] += offX; c[i + 1] += offY; }
    nc.pending.push(b);
  }

  if (oldCov.skImg) oldCov.skImg.delete();
  if (oldCov.surface) oldCov.surface.delete();
  if (oldCov.covPaint) oldCov.covPaint.delete();
  cov = nc;
}

function drawCoverageSk(canvas) {
  covEdgeWork = null;
  if (!cov) return;
  // Only rasterize batches that have aged past RENDER_DELAY, so coverage lands on the same
  // playback timeline as the render-delayed tool (see onCoverageCells). pending is FIFO in
  // arrival time, so the first not-yet-aged batch ends the drain.
  const cutoff = performance.now() - RENDER_DELAY;
  if (cov.surface) {
    // GPU render target: draw only the aged pending NEW cells onto it, then snapshot (a GPU
    // texture COW — cheap). No whole-texture upload, so no regular per-rebuild stutter.
    if (cov.pending.length && cov.pending[0].t <= cutoff) {
      // Let the last snapshot go first. While it is held, Skia keeps what it shows by copying the whole target
      // before the first cell is drawn (copy on write): on a big field's 0.1 m grid (3000 x 4000 cells, 48 MB) a
      // whole-image copy in every frame that paints, while the implement works (fork only).
      if (cov.skImg) { cov.skImg.delete(); cov.skImg = null; }
      const sk = cov.surface.getCanvas(), paint = cov.covPaint, H = cov.height;
      let lastRgb = -1, drained = 0, budget = COV_DRAIN_BUDGET;
      for (const batch of cov.pending) {
        if (batch.t > cutoff) break;
        const c = batch.cells;
        let i = batch.off || 0; // resume a batch we ran out of budget on last frame
        for (; i + 2 < c.length && budget > 0; i += 3) {
          const x = c[i], y = c[i + 1], v = c[i + 2] >>> 0; // (a<<24)|(r<<16)|(g<<8)|b
          if (v !== lastRgb) { paint.setColor(CK.Color((v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF, ((v >>> 24) & 0xFF) / 255)); lastRgb = v; covEdgeRgb = v & 0xFFFFFF; }
          sk.drawRect(CK.XYWHRect(x, H - 1 - y, 1, 1), paint); // flip: high northing at top
          covCells++; budget--;
        }
        if (i + 2 < c.length) { batch.off = i; break; } // budget hit mid-batch; finish next frame
        drained++;
      }
      cov.pending.splice(0, drained);
      cov.surface.flush();
      cov.dirty = true;
    }
    if (cov.dirty || !cov.skImg) {
      if (cov.skImg) cov.skImg.delete();
      cov.skImg = cov.surface.makeImageSnapshot();
      cov.dirty = false;
    }
  } else {
    const nowMs = performance.now();
    // 2D fallback: drain aged batches into the offscreen canvas (same RENDER_DELAY gate).
    if (cov.pending.length && cov.pending[0].t <= cutoff) {
      const H = cov.height, cctx = cov.cctx;
      let lastRgb = -1, drained = 0, budget = COV_DRAIN_BUDGET;
      for (const batch of cov.pending) {
        if (batch.t > cutoff) break;
        const c = batch.cells;
        let i = batch.off || 0; // resume a batch we ran out of budget on last frame
        for (; i + 2 < c.length && budget > 0; i += 3) {
          const x = c[i], y = c[i + 1], v = c[i + 2] >>> 0; // (a<<24)|(r<<16)|(g<<8)|b
          if (v !== lastRgb) {
            cctx.fillStyle = 'rgba(' + ((v >> 16) & 0xFF) + ',' + ((v >> 8) & 0xFF) + ',' + (v & 0xFF) + ',' + (((v >>> 24) & 0xFF) / 255) + ')';
            lastRgb = v;
          }
          // clear+fill = replace (the 2D analogue of BlendMode.Src) so re-emitted edge
          // cells set their exact alpha instead of blending toward opaque.
          cctx.clearRect(x, H - 1 - y, 1, 1);
          cctx.fillRect(x, H - 1 - y, 1, 1); // flip: high northing at offscreen top
          covCells++; budget--;
        }
        if (i + 2 < c.length) { batch.off = i; break; } // budget hit mid-batch; finish next frame
        drained++;
      }
      cov.pending.splice(0, drained);
      cov.dirty = true;
    }
    if (!cov.skImg || (cov.dirty && nowMs - (cov.lastBuild || 0) >= COV_REBUILD_MS)) {
      if (cov.skImg) cov.skImg.delete();
      cov.skImg = CK.MakeImageFromCanvasImageSource(cov.canvas);
      cov.dirty = false;
      cov.lastBuild = nowMs;
    }
  }
  if (!cov.skImg) return;
  const cs = cov.cellSize;
  const minE = cov.originE, minN = cov.originN;
  const maxE = cov.originE + cov.width * cs, maxN = cov.originN + cov.height * cs;
  if (drawCoverageWorkSk(canvas, minE, minN, maxE, maxN)) return;
  if (drawCoverageSharpSk(canvas, minE, minN, maxE, maxN)) return;
  // Bilinear (Linear), mip-free: smooths the cell-grid stair-step at the worked-area edge
  // without the per-update mip-regen cost. The surface is cleared to premultiplied
  // TRANSPARENT, so the boundary fades cleanly to transparent (no dark fringe).
  drawImageWorldSk(canvas, cov.skImg, minE, minN, maxE, maxN, CK.FilterMode.Linear, CK.MipmapMode.None);
}

// ---- A sharp edge on the painted area (fork only) ----
// Each cell of the coverage image holds the share of it painted as its alpha (an edge cell under 1,
// CoverageMapService.GetDisplayCellAlpha255), and the image is drawn with bilinear sampling, so the painted area faded
// out over one to two cells along every edge. The cell grows with the field (0.2 m and more past 25 ha, more again
// on a tablet's quality), so on a big field every side of a pass had a blurred band about half a metre wide (a
// tester's drill, 1 Dec 2026). The crisp stroke (drawCoverageEdgeSk) covers only the band's inner half, and only in
// a job painted since it opened. The painted area is now cut where the ground is half painted (COV_HALF), smoothed
// over about one screen pixel, in the texture and in the plain colour, so the edge is as sharp as the stroke's
// wherever the cells fall, and in a job opened again too. A screen that draws on the CPU keeps the fade: a shader
// over the whole painted area costs it frames.
const COV_HALF = 0.5 / 0.75; // the alpha of a cell half painted (a cell 75 % painted is drawn whole)
// Half the width of the cut, in alpha: about one device pixel at this zoom (the alpha changes by up to one a cell),
// no wider than COV_HALF is from 1, so a whole cell stays whole; zoomed out, a cell under a pixel, it is that.
function covEdgeSoftness() {
  const pxPerCell = cov.cellSize * pxPerM * dpr;
  return Math.min(1 - COV_HALF, Math.max(0.005, 0.5 / Math.max(pxPerCell, 1e-6)));
}
let covPlainPaint = null, covNoTex = null;
// The painted area in its plain colour, cut sharp (mode 2 of COV_WORK_SKSL). False when the screen draws on the CPU or
// the shader is not there: then the image is drawn with bilinear sampling, as before.
function drawCoverageSharpSk(canvas, minE, minN, maxE, maxN) {
  if (drawnByCpu() || !covWorkEffect()) return false;
  const img = cov.skImg, w = img.width(), h = img.height();
  if (!covNoTex) covNoTex = CK.Shader.MakeColor(CK.Color(0, 0, 0, 0), CK.ColorSpace.SRGB);
  if (!covPlainPaint) { covPlainPaint = new CK.Paint(); covPlainPaint.setAntiAlias(false); }
  // The canvas, the paint and the shaders are put back whatever happens: skFrame catches a throw and draws the next
  // frame on the same canvas (as drawCoverageEdgeSk), and a shader not deleted stays in CanvasKit's memory.
  const saves = canvas.getSaveCount();
  let covSh = null, sh = null;
  try {
    covSh = img.makeShaderOptions(CK.TileMode.Decal, CK.TileMode.Decal, CK.FilterMode.Linear, CK.MipmapMode.None);
    sh = covWorkFx.makeShaderWithChildren([2, 1, covEdgeSoftness()], [covSh, covNoTex]);
    covPlainPaint.setShader(sh);
    canvas.save();
    canvas.concat(perspM);
    canvas.concat([(maxE - minE) / w, 0, minE - camE, 0, -(maxN - minN) / h, maxN - camN, 0, 0, 1]);
    canvas.drawRect(CK.LTRBRect(0, 0, w, h), covPlainPaint);
  } finally {
    canvas.restoreToCount(saves);
    covPlainPaint.setShader(null);
    if (sh) sh.delete();
    if (covSh) covSh.delete();
  }
  return true;
}

// ---- The painted area's texture (Tool > Type > Painted area; fork only) ----
// With an implement's picture chosen, the painted area is drawn with the texture of its work (js/work-textures.js:
// furrows, seed rows, the swath...) instead of one plain colour, or with the coverage colour and the work's pattern
// over it. One draw as before: a shader reads the coverage image for where it is painted (and its colour) and the
// work's tile, repeated over the field, for what it looks like. The tile lies along the passes of the line in use,
// one pass wide, its left edge on a pass's edge, so the swath or the windrow sits in each pass. On a curve the passes
// bend and the tile does not: it lies along the curve's general direction (its first point to its furthest).
// Zoomed out the tile's mipmaps take it to its mean colour.
const PAINTED_AREA = { work: 0, colourWithPattern: 1, plain: 2 }; // ToolConfig.PaintedArea (PaintedAreaLook)
let covWorkFx, covWorkPaint = null, covWorkFrame = null, _covWorkPass = null, _covWorkTrack;
// mode 0 the work's texture, 1 the coverage colour with its pattern, 2 the plain colour (drawCoverageSharpSk; tex unused).
// The alpha is cut where the ground is half painted, `soft` either side (A sharp edge on the painted area, above).
const COV_WORK_SKSL = `
uniform shader cov;
uniform shader tex;
uniform float mode;
uniform float luma;
uniform float soft;
half4 main(float2 p) {
  half4 c = cov.eval(p);
  if (c.a <= 0.0) { return half4(0.0); }
  half s = half(soft);
  half a = smoothstep(half(${COV_HALF}) - s, half(${COV_HALF}) + s, c.a);
  if (mode > 1.5) { return half4(c.rgb / c.a * a, a); }
  half4 t = tex.eval(p);
  if (mode < 0.5) { return half4(t.rgb * a, a); }
  half l = dot(t.rgb, half3(0.3, 0.59, 0.11)) / half(luma);
  return half4(clamp(c.rgb / c.a * (0.35 + 0.65 * l), 0.0, 1.0) * a, a);
}`;
// The shader, made once (null when this CanvasKit can't make it: the painted area is then drawn as before).
function covWorkEffect() {
  if (covWorkFx === undefined) {
    try { covWorkFx = CK.RuntimeEffect.Make(COV_WORK_SKSL); } catch (e) { covWorkFx = null; }
    if (!covWorkFx) console.warn('painted area shader: none, drawn without it');
  }
  return covWorkFx;
}
// The work the painted area shows and how, or null for the plain colour: { tex (the tile), mode }.
function coverageWork() {
  const tl = config && config.tool, veh = config && config.vehicle;
  if (!tl || !veh || (tl.paintedArea | 0) === PAINTED_AREA.plain || drawnByCpu() || !extraOn(FX.MAP_DRAWINGS)) return null;
  // As the picture: only with the tool and vehicle type it is made for.
  const pic = IMPLEMENT_PICTURES.find(q => q.id === (tl.picture | 0));
  if (!pic || !pic.work || pic.type !== (tl.type | 0) || !pic.vehicles.includes(veh.type | 0)) return null;
  const tex = workTile(pic.work, toolWidthM() - (tl.overlap || 0));
  return tex ? { tex, mode: (tl.paintedArea | 0) === PAINTED_AREA.colourWithPattern ? 1 : 0 } : null;
}
// Where the passes lie: a point on a pass's centre line and their direction (a unit vector), from the pass the tool
// runs on (the Scene's toolPass); the last one kept while no line is in use. The direction is always the one
// pointing north (or east), so a pass driven either way gives the same tile. The point is moved a whole number of
// passes to the pass nearest the line's reference (the active track's first point), so it is the same whatever pass
// is in use: a tile two passes wide (rolled) swapped the shades of every pass painted when the line moved a pass over.
function coverageWorkFrame() {
  const tp = scene && scene.toolPass, name = tick && tick.activeTrackName;
  if (tp && tp.length >= 2 && (tp !== _covWorkPass || name !== _covWorkTrack)) {
    _covWorkPass = tp; _covWorkTrack = name;
    const a = tp[0];
    let b = tp[tp.length - 1];
    if (tp.length > 2) { let far = -1; for (const q of tp) { const d = (q.e - a.e) ** 2 + (q.n - a.n) ** 2; if (d > far) { far = d; b = q; } } }
    let dE = b.e - a.e, dN = b.n - a.n;
    const L = Math.hypot(dE, dN);
    if (L > 0.5) {
      dE /= L; dN /= L;
      if (dN < -1e-9 || (Math.abs(dN) <= 1e-9 && dE < 0)) { dE = -dE; dN = -dN; }
      let e = a.e, n = a.n;
      const ref = name && scene.tracks && scene.tracks.find(t => t.name === name);
      const pw = toolWidthM() - ((config && config.tool && config.tool.overlap) || 0);
      if (ref && ref.points.length && pw > 0.05) {
        const r = ref.points[0], k = Math.round(((r.e - e) * dN - (r.n - n) * dE) / pw);
        if (Number.isFinite(k)) { e += k * pw * dN; n -= k * pw * dE; }
      }
      covWorkFrame = { e, n, dE, dN };
    }
  }
  return covWorkFrame || { e: 0, n: 0, dE: 0, dN: 1 };
}
// The crisp edge over a texture (drawCoverageEdgeSk): the tile laid on the ground as the painted area's (world
// coordinates less the camera's), the look and the tile; null with the plain colour. Its 0.6 m stroke along each side
// of a pass was a flat colour and hid the texture on more than half of a 2 m pass.
let covEdgeWork = null;
function drawCoverageWorkSk(canvas, minE, minN, maxE, maxN) {
  covEdgeWork = null;
  const look = coverageWork();
  if (!look) return false;
  if (!covWorkEffect()) return false;
  const t = look.tex;
  if (!t.skImg) t.skImg = CK.MakeImageFromCanvasImageSource(t.canvas);
  if (!t.skImg) return false;
  const img = cov.skImg, w = img.width(), h = img.height(), cs = cov.cellSize;
  // The tile in the coverage image's pixels (x east, y south from its top-left corner): tile pixel (i, j) is i/ppm m
  // across the passes (n, to the right of the direction d) from a pass's left edge, j/ppm m along them.
  const f = coverageWorkFrame(), W = t.width, H = WORK_TILE_M, ppm = t.canvas.width / W;
  const nE = f.dN, nN = -f.dE;                       // right of the direction
  const pw = toolWidthM() - (config.tool.overlap || 0);
  // The tile's corner nearest the camera (whole tiles from the pass's left edge), so the numbers stay small.
  const e0 = f.e - nE * pw / 2, n0 = f.n - nN * pw / 2;
  const across = (camE - e0) * nE + (camN - n0) * nN, along = (camE - e0) * f.dE + (camN - n0) * f.dN;
  const k = Math.floor(across / W), j = Math.floor(along / H);
  const oE = e0 + k * W * nE + j * H * f.dE, oN = n0 + k * W * nN + j * H * f.dN;
  const s = 1 / (ppm * cs);
  const lm = [nE * s, f.dE * s, (oE - minE) / cs, -nN * s, -f.dN * s, (maxN - oN) / cs, 0, 0, 1];
  if (!covWorkPaint) { covWorkPaint = new CK.Paint(); covWorkPaint.setAntiAlias(false); }
  const saves = canvas.getSaveCount(); // put back whatever happens, as in drawCoverageSharpSk
  let covSh = null, texSh = null, sh = null;
  try {
    covSh = img.makeShaderOptions(CK.TileMode.Decal, CK.TileMode.Decal, CK.FilterMode.Linear, CK.MipmapMode.None);
    texSh = t.skImg.makeShaderOptions(CK.TileMode.Repeat, CK.TileMode.Repeat, CK.FilterMode.Linear, CK.MipmapMode.Linear, lm);
    sh = covWorkFx.makeShaderWithChildren([look.mode, t.luma, covEdgeSoftness()], [covSh, texSh]);
    covWorkPaint.setShader(sh);
    canvas.save();
    canvas.concat(perspM);
    canvas.concat([(maxE - minE) / w, 0, minE - camE, 0, -(maxN - minN) / h, maxN - camN, 0, 0, 1]);
    canvas.drawRect(CK.LTRBRect(0, 0, w, h), covWorkPaint);
  } finally {
    canvas.restoreToCount(saves);
    covWorkPaint.setShader(null);
    if (sh) sh.delete();
    if (texSh) texSh.delete();
    if (covSh) covSh.delete();
  }
  covEdgeWork = { mode: look.mode, luma: t.luma, img: t.skImg,
                  lm: [nE / ppm, f.dE / ppm, oE - camE, nN / ppm, f.dN / ppm, oN - camN, 0, 0, 1] };
  return true;
}
// Crisp worked-area edge — the server-fed vector perimeter (only segments that don't adjoin
// another pass), stroked in the coverage colour over the raster so the soft alpha-AA feather
// is replaced by a sharp boundary. Bounded by perimeter length, so cost is ~flat regardless
// of field size. Stroke width 0.6 m (covers the feather): the host sends the line 0.3 m inside
// the swept edge (EDGE_STROKE_WIDTH in CoverageMapService), so the stroke ends at the edge of the
// tool, and the caps are butt so it doesn't run past the ends of a pass either (#325). Polylines
// are broken at the near plane per vertex (see below). Reloaded fields have no perimeter
// (graceful fall back to feather).
// Tilted, the 0.6 m are on the ground (fork only): drawn in screen pixels, 0.6 m times pxPerM, the
// stroke was 0.6 m only where pxPerM holds; in 3D the ground further away is smaller on the
// screen, and there it reached metres past the painted area and the field's edge (a tester's
// tablet with the work's texture, 25 Nov 2026; in the plain colour too).
const EDGE_PIECE = 8; // points a stroke of the edge is drawn in (below)
function drawCoverageEdgeSk(canvas) {
  if (EDGE_OFF || !coverageEdges || !coverageEdges.length) return;
  const p = SKP.covEdge || (SKP.covEdge = (() => {
    const q = new CK.Paint(); q.setStyle(CK.PaintStyle.Stroke); q.setAntiAlias(true);
    q.setStrokeCap(CK.StrokeCap.Butt); q.setStrokeJoin(CK.StrokeJoin.Round); return q;
  })());
  const c = covEdgeRgb;
  p.setColor(CK.Color((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF, 1));
  // Seen from straight above (pitch 0) the ground's scale is the same all over the screen, so the stroke is drawn in
  // screen pixels, 0.6 m times pxPerM (at least a pixel), as it always was. Tilted (fork only), it is drawn in
  // camera-relative metres under the ground's projection (perspM), so it is 0.6 m wide on the ground everywhere.
  // Through the perspective matrix the zoomed-out top view with the texture drew at two thirds of its rate
  // (SwiftShader, 8,500 edge points); tilted, both ways cost the same.
  const M = perspM, flat = Math.abs(M[12]) + Math.abs(M[13]) <= 1e-9 * Math.abs(M[15]);
  // Over a texture the stroke is the same texture (fork only), the tile laid on the ground as the painted area's:
  // tilted, the canvas is on the ground; from above, the tile's place is taken to the screen by the ground's
  // projection (perspM's x, y and w rows on a point of the ground).
  let edgeSh = null;
  if (covEdgeWork && covWorkFx) {
    let lm = covEdgeWork.lm;
    if (flat) {
      const w = lm, H = [M[0], M[1], M[3], M[4], M[5], M[7], M[12], M[13], M[15]];
      lm = new Array(9);
      for (let r = 0; r < 3; r++) for (let k = 0; k < 3; k++) lm[r * 3 + k] = H[r * 3] * w[k] + H[r * 3 + 1] * w[3 + k] + H[r * 3 + 2] * w[6 + k];
    }
    const tex = covEdgeWork.img.makeShaderOptions(CK.TileMode.Repeat, CK.TileMode.Repeat, CK.FilterMode.Linear, CK.MipmapMode.Linear, lm);
    const col = CK.Shader.MakeColor(CK.Color((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF, 1), CK.ColorSpace.SRGB);
    edgeSh = covWorkFx.makeShaderWithChildren([covEdgeWork.mode, covEdgeWork.luma, 0.01], [col, tex]); // col is opaque: never cut
    tex.delete(); col.delete();
    p.setShader(edgeSh);
  }
  p.setStrokeWidth(flat ? Math.max(1, 0.6 * pxPerM) : 0.6);
  // Near-plane gate: a vertex at/behind the near plane (homogeneous w < NEAR) projects to a
  // huge/flipped coord, so a polyline crossing behind the camera would shoot a stroke to infinity
  // (seen on zoom/tilt). Each run in front is drawn on its own, a segment that crosses the plane
  // cut where it crosses, as lineCmds does (fork only): gated per vertex, a segment with one end
  // behind was left out whole, its part in front too.
  // Tilted, NEAR is the near plane (w = 1): the stroke's sides, 0.3 m off its line, change w by
  // under 0.3, so they stay in front of the camera too.
  const NEAR = flat ? 0.02 : 1;
  // From above: screen pixels. Tilted: metres from the camera, subtracted here in f64 (see buildScreenMatrix).
  const at = (e, n) => flat ? w2s(e, n) : [e - camE, n - camN];
  const cut = (a, wa, b, wb) => { const t = (NEAR - wa) / (wb - wa); return at(a.e + (b.e - a.e) * t, a.n + (b.n - a.n) * t); };
  const flush = (cmds) => {
    if (cmds && cmds.length >= 6) { const path = CK.Path.MakeFromCmds(cmds); if (path) { canvas.drawPath(path, p); path.delete(); } }
  };
  // The canvas and the shader are put back whatever happens: skFrame catches a throw and draws
  // the next frame on the same canvas.
  const saves = canvas.getSaveCount();
  try {
    if (!flat) { canvas.save(); canvas.concat(M); }
    for (const pl of coverageEdges) {
      if (pl.length < 2) continue;
      let cmds = null, prev = null, wPrev = 0;
      for (let i = 0; i < pl.length; i++) {
        const q = pl[i], w = pw(q.e, q.n);
        if (w < NEAR) { // behind the near plane: end the run where the segment crosses it
          if (cmds) { const xy = cut(prev, wPrev, q, w); cmds.push(CK.LINE_VERB, xy[0], xy[1]); }
          flush(cmds); cmds = null;
        } else {
          if (!cmds) {
            cmds = [];
            if (prev && wPrev < NEAR) { const xy = cut(prev, wPrev, q, w); cmds.push(CK.MOVE_VERB, xy[0], xy[1]); }
          }
          const xy = at(q.e, q.n);
          cmds.push(cmds.length ? CK.LINE_VERB : CK.MOVE_VERB, xy[0], xy[1]);
          // A long line in pieces (fork only): Skia strokes a bent anti-aliased path through a mask the size of its
          // box on the screen, so every pass's edge across the view cost a mask of the whole screen: with rows skipped
          // both sides of each pass are edges, and 24 of them took 45 ms a frame (SwiftShader, 3D at 12 px/m), 2 ms
          // in pieces. A piece is EDGE_PIECE points (about 14 m at the host's 2 m); the next one starts a segment
          // back, so the join at the point where it was cut is drawn whole.
          if (cmds.length >= EDGE_PIECE * 3) {
            const n = cmds.length;
            flush(cmds); cmds = [CK.MOVE_VERB, cmds[n - 5], cmds[n - 4], CK.LINE_VERB, xy[0], xy[1]];
          }
        }
        prev = q; wPrev = w;
      }
      flush(cmds);
    }
  } finally {
    canvas.restoreToCount(saves);
    if (edgeSh) { p.setShader(null); edgeSh.delete(); }
  }
}
// Tool/section footprint — section bars perpendicular to the (dead-reckoned) tool
// heading, coloured by ColorCode. Same geometry as the 2D toolFootprint().
// Tool footprint: each section a filled 2 m-deep rect (coloured by ColorCode) with a
// thin black outline + a 0.05 m inter-section gap. The four
// world corners come from the perpendicular (left/right) and forward (depth) directions;
// all four are projected via w2s (the tool is always near the camera, so no near-plane
// clipping is needed) and filled/stroked as a quad.
function toolFootprintSk(canvas) {
  const t = renderTool();
  if (!t || !scene || !scene.toolSections || !scene.toolSections.length) return;
  if (!t.e && !t.n) return;
  const perp = t.heading + Math.PI / 2;
  const ps = Math.sin(perp), pc = Math.cos(perp);        // perpendicular (right) dir
  const hs = Math.sin(t.heading), hc = Math.cos(t.heading); // forward (depth) dir
  // toolDepth 2 m, 0.05 m gap; over an implement's picture a thin strip where it works (implementStrip).
  const depth = implementPictureOn ? implementStrip.half : 1.0, halfGap = 0.025;
  const along = implementPictureOn ? implementStrip.ahead : 0;
  const secs = (tick && tick.sections) || [];
  const quad = (L, R) => {
    const cmds = [];
    const corners = [[L, -depth], [R, -depth], [R, depth], [L, depth]];
    for (let k = 0; k < 4; k++) {
      const off = corners[k][0], d = corners[k][1];
      const xy = w2s(t.e + ps * off + hs * (d + along), t.n + pc * off + hc * (d + along));
      cmds.push(k === 0 ? CK.MOVE_VERB : CK.LINE_VERB, xy[0], xy[1]);
    }
    cmds.push(CK.CLOSE_VERB);
    return CK.Path.MakeFromCmds(cmds);
  };
  for (let i = 0; i < scene.toolSections.length; i++) {
    const span = scene.toolSections[i];
    const L = span.left + halfGap, R = span.right - halfGap;
    if (R - L < 0.01) continue;
    const path = quad(L, R);
    if (!path) continue;
    canvas.drawPath(path, SKP.sectionFill[secs[i]] || SKP.sectionFill[5]);
    canvas.drawPath(path, SKP.sectionOutline);
    path.delete();
  }
}
// The real implement, from a GPS on it (fork only; UDP 9990, ImplementGpsService): the Tick says where its
// working centre and antenna are against the model's implement (across / along its heading, its heading less the
// model's), so it is drawn from the model's implement as drawn and moves with it. A dashed magenta line where it
// really works, as wide as the tool, its centre line to the tractor's pin, and the antenna. Paler when the fix was not
// of the tractor's instant; not drawn once the fix is 2 s old.
function implementGpsSk(canvas) {
  const ip = tick && tick.implementPose, t = renderTool();
  if (!ip || !t || !(ip.age < 2) || (!t.e && !t.n)) return;
  if (!SKP.implGps) {
    SKP.implGps = new CK.Paint();
    SKP.implGps.setStyle(CK.PaintStyle.Stroke);
    SKP.implGps.setAntiAlias(true);
    SKP.implGps.setStrokeCap(CK.StrokeCap.Round);
    SKP.implGpsDash = CK.PathEffect.MakeDash([10, 6], 0);
    SKP.implGpsDot = new CK.Paint();
    SKP.implGpsDot.setStyle(CK.PaintStyle.Fill);
    SKP.implGpsDot.setAntiAlias(true);
  }
  const col = ckColor(ip.ready === 1 ? '#FF2BD6' : 'rgba(255,43,214,0.5)');
  SKP.implGps.setColor(col);
  SKP.implGpsDot.setColor(col);
  // the model's frame: right and ahead of its heading
  const hs = Math.sin(t.heading), hc = Math.cos(t.heading);
  const at = (across, along) => ({ e: t.e + hc * across + hs * along, n: t.n - hs * across + hc * along });
  const work = at(ip.across, ip.along);
  const h = t.heading + ip.headingDiff * Math.PI / 180;
  const rs = Math.cos(h), rc = -Math.sin(h);                  // right of the real heading
  let left = -1.5, right = 1.5;
  const secs = scene && scene.toolSections;
  if (secs && secs.length) { left = secs[0].left; right = secs[secs.length - 1].right; }
  SKP.implGps.setStrokeWidth(4);
  SKP.implGps.setPathEffect(SKP.implGpsDash);
  strokePtsSk(canvas, [{ e: work.e + rs * left, n: work.n + rc * left }, { e: work.e + rs * right, n: work.n + rc * right }], false, SKP.implGps);
  SKP.implGps.setPathEffect(null);
  SKP.implGps.setStrokeWidth(2);
  if (tick.hitchE != null && (tick.hitchE || tick.hitchN))
    strokePtsSk(canvas, [{ e: tick.hitchE, n: tick.hitchN }, work], false, SKP.implGps);
  const ant = at(ip.antAcross, ip.antAlong);
  if (pw(ant.e, ant.n) < 1.0) return;                         // behind the near plane
  const xy = w2s(ant.e, ant.n);
  canvas.drawCircle(xy[0], xy[1], 5, SKP.implGpsDot);
}
// Lightbar — screen-space LED strip, identical logic/geometry to the 2D
// lightbar(). The arrow + cm/label text lives in the HUD div (no CanvasKit font
// bundled), so here we draw only the LEDs. Drawn in CSS px
// (under renderSkia's scale(dpr)), so it must run before canvas.restore().
function lightbarSk(canvas) {
  // The Light bar / Steer bar style picks what's drawn (AgOpenGPS isLightBarNotSteerBar);
  // On/Off hides either (isLightbarOn, #479). GuidanceBarOn has no control and stays on.
  const cfg = config && config.autosteer;
  if (!tick || !tick.guidanceActive || !cfg || !cfg.guidanceBarOn) return;
  if (!cfg.lightbarEnabled) return;
  if (cfg.steerBarEnabled) { steerBarSk(canvas, steerCy); return; } // in #lb-steer, under the readout
  // As AgOpenGPS: the cells either side of the readout, on its row (body.lightbar #lb), lit
  // outwards from it on the side to steer. No centre cell: the readout's ● is on the line.
  const SIDE = 7, W = 18, H = 16, GAP = 4;
  // AutoSteer › cm per pixel (AgOpenGPS lightbarCmPerPixel): cm of XTE per lit cell (#110).
  const cpp = Math.max(1, (cfg.cmPerPixel | 0) || 5);
  const val = tick.crossTrackError || 0, PER = cpp / 100; // + = right of line
  const lit = Math.min(Math.round(Math.abs(val) / PER), SIDE);
  const steerLeft = val > 0; // lights point the way to STEER
  const litCol = steerLeft ? '#ff7a3d' : '#39FF6A';
  // Scaled with the HUD (hudK), as the readout beside it, but never wider than the screen allows.
  // Clear of the readout and, when shown, the tram dots beside it.
  const tram = tramLightsEl.classList.contains('show') ? LB_TRAM_W * hudK : 0;
  const inner0 = (k) => Math.max(40 * k, lbHalfW + tram + 10 * k);
  let k = hudK;
  while (k > 0.5 && inner0(k) + SIDE * (W + GAP) * k > 0.47 * vw) k -= 0.05;
  const inner = inner0(k), w = W * k, h = H * k, g = GAP * k, top = lbCy - h / 2;
  // The 14 cells are drawn as five paths (shadows, dark cells, lit cells, upper and lower facets), not four
  // paths each: 56 paths made and filled in every frame cost a slow tablet a millisecond and more (fork only).
  const cmds = { shadow: [], dark: [], lit: [], upper: [], lower: [] };
  for (let i = 1; i <= SIDE; i++) {
    const off = inner + (i - 1) * (w + g);
    for (const left of [true, false]) {
      const on = left === steerLeft && i <= lit;
      const dir = left ? -1 : 1; // arrows point outwards, the way to steer
      lbArrowCmds(cmds, vw / 2 + dir * off, top, dir * w, h, k, on);
    }
  }
  for (const [key, col] of [['shadow', 'rgba(0,0,0,0.45)'], ['dark', '#1c2230'], ['lit', litCol],
                            ['upper', 'rgba(255,255,255,0.28)'], ['lower', 'rgba(0,0,0,0.22)']]) {
    if (!cmds[key].length) continue;
    const path = CK.Path.MakeFromCmds(cmds[key]);
    if (!path) continue;
    SKP.lbFill.setColor(ckColor(col));
    canvas.drawPath(path, SKP.lbFill);
    path.delete();
  }
}
// One light bar cell: a notched arrow from its tail at x (w < 0 points left), faceted to look
// 3D (upper half lighter, lower half darker) over a small shadow. Its outlines are added to the
// light bar's paths (lightbarSk draws each once): the cells never overlap, so all the shadows,
// then all the cells, then all the facets look as each cell drawn in turn.
function lbArrowCmds(cmds, x, y, w, h, k, on) {
  const tail = [x, y], tip = [x + w, y + h / 2], foot = [x, y + h], notch = [x + w * 0.3, y + h / 2];
  const poly = (out, pts, dy = 0) => {
    pts.forEach(([px, py], i) => out.push(i ? CK.LINE_VERB : CK.MOVE_VERB, px, py + dy));
    out.push(CK.CLOSE_VERB);
  };
  const all = [tail, tip, foot, notch];
  poly(cmds.shadow, all, 2 * k);
  poly(on ? cmds.lit : cmds.dark, all);
  poly(cmds.upper, [tail, tip, notch]);
  poly(cmds.lower, [notch, tip, foot]);
}
// Steer bar (AgOpenGPS DrawSteerBarText): the steer angle error (actual − commanded) as a
// yellow bar from the centre, its length the error (up to 12°), lying on the side away from
// the turn; an olive arrow at the centre and a green one at the bar's end point the way to
// turn the wheel. Nothing inside the dead zone (0.2°, 0.5° under AutoSteer); smaller and at
// half strength under AutoSteer.
function steerBarSk(canvas, cy) {
  const auto = !!(tick.op && tick.op.autoSteer);
  const err = tick.steerAngleError || 0;
  if (Math.abs(err) < (auto ? 0.5 : 0.2)) return;
  const k = hudK;                                // HUD scale × UI zoom, as the light bar
  const spacing = Math.max(28, vw / 50);
  const cx = vw / 2;
  const turn = err > 0 ? -1 : 1;                 // + error: turn left (as the light bar)
  const endX = cx - turn * (Math.min(Math.abs(err), 12) * spacing + 35 * k);
  // AgOpenGPS's shapes, sized to the light bar's strip so the readout under it stays clear.
  const half = (auto ? 7 : 10) * k;                    // arrow half-height
  const point = half + 14 * k;                       // arrow length (AgOpenGPS offset + pointy)
  const a = auto ? 0.5 : 1;
  const f = SKP.sbFill, l = SKP.sbLine;
  // The bar: black under yellow.
  l.setStrokeCap(CK.StrokeCap.Butt);
  for (const [w, col] of [[(auto ? 5 : 9) * k, `rgba(0,0,0,${a})`], [(auto ? 3 : 6) * k, `rgba(242,251,102,${a})`]]) {
    l.setStrokeWidth(w); l.setColor(ckColor(col));
    canvas.drawLine(cx, cy, endX, cy, l);
  }
  l.setStrokeWidth(2); l.setColor(ckColor(`rgba(0,0,0,${a})`));
  for (const [x, col] of [[endX, `rgba(0,252,0,${a})`], [cx, `rgba(201,201,0,${a})`]]) {
    const path = CK.Path.MakeFromCmds([
      CK.MOVE_VERB, x, cy - half,
      CK.LINE_VERB, x + turn * point, cy,
      CK.LINE_VERB, x, cy + half,
      CK.CLOSE_VERB,
    ]);
    if (!path) continue;
    f.setColor(ckColor(col));
    canvas.drawPath(path, f);
    canvas.drawPath(path, l);
    path.delete();
  }
}
