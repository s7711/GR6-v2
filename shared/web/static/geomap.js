// Reusable canvas-based local-tangent-plane map: gridlines, scale bar,
// zoom presets, drag-to-pan, and named "layers" of {lat, lon, ...}
// points drawn as a polyline and/or dots, plus a single "current
// position" marker. First built (independently, twice) for aruco's Map
// page and navigate's Run page — promoted here once a third consumer
// (navigate's Create Path page) needed the same thing. See
// ui-style.md's shared-asset-promotion convention.
//
// Usage:
//   const map = createGeoMap(canvasEl, wrapperEl, ".zoom-btn");
//   map.setLayer("path", pointsArray, { color: "#6c757d", dots: false });
//   map.setCurrent(lat, lon);
//   map.resize(); // call once on load, and whenever a layer changes
//   map.onHover((hit) => { ... }); // added 2026-08-12 for navigate's Log
//     Viewer page - hit is {layer, point} for whatever's nearest the
//     mouse, or null; point is the exact object passed into setLayer,
//     so it carries whatever extra fields the caller's points had
//   map.onClick((hit) => { ... }); // 2026-12-21, viewer's Map page - a
//     click or tap that didn't drag; hit is {layer, kind, point, line?}
//     for the nearest point, line vertex or cell (style.lines/cells
//     included, image layers not), or null
//   Map-layer styles (2026-12-20, viewer's Map page): style.image,
//     style.polygons, style.lines and style.cells - see draw() below.
//
// Pan/zoom (added 2026-09-13): drag the canvas (mouse or touch, via
// Pointer Events) to pan, scroll/pinch-free mouse wheel to zoom in
// small steps - both purely client-side view state (`center`/
// `zoomMode` below), so they never touch whatever `current`/layers the
// caller keeps pushing in. Once you've dragged, the view deliberately
// stays put even as `current` keeps moving (Ben's call: "closer to how
// a normal map behaves once you've dragged it" - see the missions Run
// page's map discussion) - clicking *any* zoom preset button (including
// re-clicking the one already active, e.g. "Auto") is the way back to
// following the live position again, rather than a separate "recenter"
// control - see setZoom below.

function createGeoMap(canvasEl, wrapperEl, zoomButtonsSelector) {
  const ctx = canvasEl.getContext("2d");
  let zoomMode = "auto";
  let current = null; // {lat, lon}
  let center = null; // {lat, lon} - explicit override for referencePoint(), draws no marker of its own (see setCurrent for that) - used by the path editor to recentre on the selected point
  const layers = {}; // name -> {points: [{lat, lon, ...}], style: {...}}
  // Snapshot of the projection actually used by the last successful
  // draw() - set at the end of draw(), read by findNearestPoint/onHover
  // below (added 2026-08-12, for the Log Viewer's chart<->map cursor
  // linking) so a caller can invert a mouse pixel back to "which
  // plotted point is this nearest to" without redoing draw()'s own
  // projection math itself. null until the first successful draw
  // (i.e. once a reference point exists - see referencePoint()).
  let lastProjection = null;

  // Local tangent-plane offset (metres), recomputed fresh every draw
  // from whatever the current reference point is — simple
  // equirectangular approximation, fine at this project's scale, not
  // used for anything aiding-critical (that's shared/geodesy.py's job,
  // server-side).
  function offsetMetres(lat, lon, ref) {
    const metresPerDegLat = 111320;
    const metresPerDegLon = 111320 * Math.cos((ref.lat * Math.PI) / 180);
    return { north: (lat - ref.lat) * metresPerDegLat, east: (lon - ref.lon) * metresPerDegLon };
  }

  function referencePoint() {
    if (center) return center;
    if (current) return current;
    for (const name in layers) {
      if (layers[name].points.length) return layers[name].points[0];
    }
    return null;
  }

  function niceSpacing(metresAcross, targetLines) {
    const raw = metresAcross / targetLines;
    const pow10 = Math.pow(10, Math.floor(Math.log10(raw)));
    const candidates = [1, 2, 5, 10].map((m) => m * pow10);
    return candidates.reduce((best, c) => (Math.abs(c - raw) < Math.abs(best - raw) ? c : best));
  }

  function setLayer(name, points, style) {
    layers[name] = { points: points || [], style: style || {} };
  }

  function setCurrent(lat, lon) {
    current = lat !== undefined && lon !== undefined ? { lat, lon } : null;
  }

  function setCenter(lat, lon) {
    center = lat !== undefined && lon !== undefined ? { lat, lon } : null;
  }

  function setZoom(mode) {
    zoomMode = mode;
    // Any preset button (even re-clicking the one already active) drops
    // a manual pan/recentre override - the one way back to "follow
    // whatever this page normally centres on" (current position, or a
    // caller's own setCenter - e.g. edit-path's "recentre on the
    // selected point") without a separate recentre control. Freehand
    // wheel-zoom below deliberately does NOT go through setZoom, so it
    // never disturbs an in-progress pan.
    center = null;
    if (zoomButtonsSelector) {
      document.querySelectorAll(zoomButtonsSelector).forEach((btn) => {
        const active = btn.dataset.zoom === String(mode);
        btn.classList.toggle("btn-primary", active);
        btn.classList.toggle("btn-outline-secondary", !active);
      });
    }
    draw();
  }

  // Wire up the zoom buttons themselves — passing zoomButtonsSelector
  // both drives this and setZoom's own active-button styling above, so
  // there's one place a caller needs to touch, not two.
  if (zoomButtonsSelector) {
    document.querySelectorAll(zoomButtonsSelector).forEach((btn) => {
      btn.addEventListener("click", () => {
        setZoom(btn.dataset.zoom === "auto" ? "auto" : parseFloat(btn.dataset.zoom));
      });
    });
  }

  // A freehand zoom level (wheel) clears every preset button's active
  // styling, same as a level between two of the fixed choices wouldn't
  // match any of them - not wired through setZoom, since that would
  // also clear a manual pan (see setZoom's own comment above).
  function clearZoomButtonStyling() {
    if (!zoomButtonsSelector) return;
    document.querySelectorAll(zoomButtonsSelector).forEach((btn) => {
      btn.classList.remove("btn-primary");
      btn.classList.add("btn-outline-secondary");
    });
  }

  // --- Drag-to-pan and wheel-zoom (added 2026-09-13) ---
  // Pointer Events cover mouse, touch and pen with one code path.
  // Panning moves `center` incrementally (each move only shifts by the
  // pixel delta since the *previous* move, not the total since
  // pointerdown) rather than computing a single delta at drag-end, so
  // the map visibly tracks the drag in real time.
  canvasEl.style.touchAction = "none"; // otherwise a touch drag also scrolls the page underneath
  canvasEl.style.cursor = "grab";
  let dragging = false;
  let lastPointerX = 0;
  let lastPointerY = 0;
  let downX = 0, downY = 0;      // where the pointer went down - a click is a press that didn't move

  canvasEl.addEventListener("pointerdown", (e) => {
    if (e.pointerType === "mouse" && e.button !== 0) return; // left-button/primary-touch only
    if (!lastProjection) return; // nothing drawn yet to pan against
    dragging = true;
    canvasEl.setPointerCapture(e.pointerId);
    canvasEl.style.cursor = "grabbing";
    lastPointerX = e.clientX;
    lastPointerY = e.clientY;
    downX = e.clientX;
    downY = e.clientY;
    if (!center) {
      // Seed the override from whatever's actually showing right now
      // (current position, or a layer point via referencePoint's own
      // fallback) - the drag then starts exactly where the view already
      // was, rather than jumping.
      const ref = referencePoint();
      if (ref) center = { lat: ref.lat, lon: ref.lon };
    }
  });

  canvasEl.addEventListener("pointermove", (e) => {
    if (!dragging || !center) return;
    const dxPx = e.clientX - lastPointerX;
    const dyPx = e.clientY - lastPointerY;
    lastPointerX = e.clientX;
    lastPointerY = e.clientY;
    if (dxPx === 0 && dyPx === 0) return;

    // Same local-tangent-plane approximation as offsetMetres, inverted:
    // dragging right/down must reveal what's to the west/north of the
    // old centre, i.e. the reference point itself moves west/north -
    // see the pan design discussion for the full derivation.
    const metresPerPx = lastProjection.metresPerPx;
    const metresPerDegLat = 111320;
    const metresPerDegLon = 111320 * Math.cos((center.lat * Math.PI) / 180);
    center = {
      lat: center.lat + (dyPx * metresPerPx) / metresPerDegLat,
      lon: center.lon + (-dxPx * metresPerPx) / metresPerDegLon,
    };
    draw();
  });

  function endDrag() {
    dragging = false;
    canvasEl.style.cursor = "grab";
  }
  canvasEl.addEventListener("pointerup", endDrag);
  canvasEl.addEventListener("pointercancel", endDrag);

  const ZOOM_WHEEL_FACTOR = 1.15; // per wheel notch - a good default "feel", not worth a config knob
  canvasEl.addEventListener("wheel", (e) => {
    if (!lastProjection) return;
    e.preventDefault();
    const factor = e.deltaY > 0 ? ZOOM_WHEEL_FACTOR : 1 / ZOOM_WHEEL_FACTOR; // scroll down/away = zoom out, same convention as most map UIs
    zoomMode = Math.max(0.5, lastProjection.metresAcross * factor);
    clearZoomButtonStyling();
    draw();
  }, { passive: false });

  function resize() {
    // data-height="<px>" on the wrapper (2026-12-29, the planner's History
    // page - a map halfway down a long page): a fixed height instead of
    // filling to the bottom of the window.
    const top = wrapperEl.getBoundingClientRect().top;
    const fixed = parseFloat(wrapperEl.dataset.height);
    const height = fixed > 0 ? fixed : Math.max(200, window.innerHeight - top - 16);
    wrapperEl.style.height = height + "px";
    canvasEl.width = wrapperEl.clientWidth;
    canvasEl.height = wrapperEl.clientHeight;
    draw();
  }

  function draw() {
    ctx.clearRect(0, 0, canvasEl.width, canvasEl.height);
    const ref = referencePoint();
    if (!ref) {
      ctx.fillStyle = "#6c757d";
      ctx.font = "14px sans-serif";
      ctx.fillText("Waiting for a position fix…", 12, 24);
      return;
    }

    const offsetLayers = {};
    for (const name in layers) {
      offsetLayers[name] = layers[name].points.map((p) => ({ ...p, ...offsetMetres(p.lat, p.lon, ref) }));
    }
    const currentOffset = current ? offsetMetres(current.lat, current.lon, ref) : null;

    const shortSide = Math.min(canvasEl.width, canvasEl.height);
    let metresAcross;
    if (zoomMode === "auto") {
      // background layers (e.g. a persistent context layer covering the
      // whole garden, added 2026-09-14 for wheelspeed's scale-factor
      // map) are context, not the thing being framed - included here
      // they'd blow "auto" out to fit the whole layer even when looking
      // at one small file's trail.
      const all = Object.entries(offsetLayers).filter(([name]) => !layers[name].style.background).flatMap(([, pts]) => pts);
      if (currentOffset) all.push(currentOffset);
      const extent = all.reduce((m, p) => Math.max(m, Math.abs(p.north), Math.abs(p.east)), 1.0);
      metresAcross = Math.max(2.0, extent * 2 * 1.25);
    } else {
      metresAcross = zoomMode;
    }

    const metresPerPx = metresAcross / shortSide;
    const cx = canvasEl.width / 2;
    const cy = canvasEl.height / 2;
    const toCanvas = (p) => ({ x: cx + p.east / metresPerPx, y: cy - p.north / metresPerPx });

    const spacing = niceSpacing(metresAcross, 7);
    const halfWidthM = cx * metresPerPx;
    const halfHeightM = cy * metresPerPx;
    ctx.strokeStyle = "#dee2e6";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = Math.ceil(-halfWidthM / spacing); i * spacing <= halfWidthM; i++) {
      const x = cx + (i * spacing) / metresPerPx;
      if (x >= 0 && x <= canvasEl.width) { ctx.moveTo(x, 0); ctx.lineTo(x, canvasEl.height); }
    }
    for (let i = Math.ceil(-halfHeightM / spacing); i * spacing <= halfHeightM; i++) {
      const y = cy - (i * spacing) / metresPerPx;
      if (y >= 0 && y <= canvasEl.height) { ctx.moveTo(0, y); ctx.lineTo(canvasEl.width, y); }
    }
    ctx.stroke();

    // Background layers first (so anything else drawn on top - a file's
    // own trail, current position - is never hidden underneath one; see
    // the auto-zoom comment above for why "background" exists), then
    // ordered among themselves by zIndex ascending (added 2026-09-14 for
    // multiple background point layers, e.g. viewer's wheelspeed
    // scale-factor map - higher zIndex draws on top of lower).
    const layerNames = Object.keys(offsetLayers).sort((a, b) => {
      const bgA = layers[a].style.background, bgB = layers[b].style.background;
      if (!!bgA !== !!bgB) return bgA ? -1 : 1;
      if (bgA && bgB) return (layers[a].style.zIndex || 0) - (layers[b].style.zIndex || 0);
      return 0;
    });
    for (const name of layerNames) {
      const style = layers[name].style;
      const pts = offsetLayers[name];
      const color = style.color || "#6c757d";
      ctx.globalAlpha = style.opacity ?? 1;
      // --- Map-layer styles (added 2026-12-20 for viewer's Map page, see
      // viewer-prd.md "Map layers"). Each is drawn from its own style
      // field, not from `points`, which a caller can keep for auto-zoom
      // and hover (or leave empty). ---
      // style.image = {img, north, south, east, west}: a picture placed by
      // its lat/lon bounds, so it zooms and pans with everything else.
      if (style.image && style.image.img && style.image.img.complete && style.image.img.naturalWidth) {
        const im = style.image;
        const nw = toCanvas(offsetMetres(im.north, im.west, ref));
        const se = toCanvas(offsetMetres(im.south, im.east, ref));
        ctx.imageSmoothingEnabled = false; // keep map cells crisp when zoomed in
        ctx.drawImage(im.img, nw.x, nw.y, se.x - nw.x, se.y - nw.y);
        ctx.imageSmoothingEnabled = true;
      }
      // style.polygons = [[{lat, lon}, ...], ...]: closed outlines, filled
      // with style.fill (if given) and stroked with color.
      if (style.polygons) {
        for (const ring of style.polygons) {
          if (ring.length < 2) continue;
          ctx.beginPath();
          ring.forEach((p, i) => {
            const c = toCanvas(offsetMetres(p.lat, p.lon, ref));
            if (i === 0) ctx.moveTo(c.x, c.y); else ctx.lineTo(c.x, c.y);
          });
          ctx.closePath();
          if (style.fill) { ctx.fillStyle = style.fill; ctx.fill(); }
          ctx.strokeStyle = color;
          ctx.lineWidth = style.lineWidth || 2;
          ctx.stroke();
        }
      }
      // style.lines = [[{lat, lon, ...}, ...], ...]: separate polylines in
      // one layer (e.g. one per recording), each coloured by
      // style.lineColorFn(line, i) if given.
      if (style.lines) {
        ctx.lineWidth = style.lineWidth || 2;
        ctx.lineJoin = "round";
        style.lines.forEach((line, li) => {
          if (line.length < 2) return;
          ctx.strokeStyle = style.lineColorFn ? style.lineColorFn(line, li) : color;
          ctx.beginPath();
          line.forEach((p, i) => {
            const c = toCanvas(offsetMetres(p.lat, p.lon, ref));
            if (i === 0) ctx.moveTo(c.x, c.y); else ctx.lineTo(c.x, c.y);
          });
          ctx.stroke();
        });
      }
      // style.cells = {size_m, items: [{lat, lon, ...}]}: squares of
      // size_m centred on each item, filled by style.colorFn(item, i).
      if (style.cells) {
        const sidePx = Math.max(1, style.cells.size_m / metresPerPx);
        style.cells.items.forEach((p, i) => {
          const c = toCanvas(offsetMetres(p.lat, p.lon, ref));
          if (c.x < -sidePx || c.y < -sidePx || c.x > canvasEl.width + sidePx || c.y > canvasEl.height + sidePx) return;
          ctx.fillStyle = style.colorFn ? style.colorFn(p, i) : color;
          ctx.fillRect(c.x - sidePx / 2, c.y - sidePx / 2, sidePx, sidePx);
        });
      }
      if (style.line !== false && pts.length > 1) {
        ctx.strokeStyle = color;
        ctx.lineWidth = style.lineWidth || 2;
        ctx.beginPath();
        pts.forEach((p, i) => {
          const c = toCanvas(p);
          if (i === 0) ctx.moveTo(c.x, c.y); else ctx.lineTo(c.x, c.y);
        });
        ctx.stroke();
      }
      if (style.dots) {
        pts.forEach((p, i) => {
          const c = toCanvas(p);
          ctx.fillStyle = style.colorFn ? style.colorFn(p, i) : color;
          ctx.beginPath();
          ctx.arc(c.x, c.y, style.dotRadius || 4, 0, 2 * Math.PI);
          ctx.fill();
          if (style.labels) {
            ctx.fillStyle = "#212529";
            ctx.font = "12px sans-serif";
            ctx.fillText(String(style.labelFn ? style.labelFn(p, i) : i), c.x + 6, c.y - 6);
          }
        });
      }
      ctx.globalAlpha = 1;
    }

    if (currentOffset) {
      const c = toCanvas(currentOffset);
      ctx.fillStyle = "#0d6efd";
      ctx.beginPath();
      ctx.arc(c.x, c.y, 5, 0, 2 * Math.PI);
      ctx.fill();
    }

    const barMetres = spacing;
    const barPx = barMetres / metresPerPx;
    const bx = 16, by = canvasEl.height - 16;
    ctx.strokeStyle = "#212529";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(bx, by); ctx.lineTo(bx + barPx, by);
    ctx.moveTo(bx, by - 5); ctx.lineTo(bx, by + 5);
    ctx.moveTo(bx + barPx, by - 5); ctx.lineTo(bx + barPx, by + 5);
    ctx.stroke();
    ctx.fillStyle = "#212529";
    ctx.font = "12px sans-serif";
    ctx.fillText(`${barMetres} m`, bx, by - 8);

    lastProjection = { ref, metresPerPx, cx, cy, metresAcross };
  }

  // Nearest plotted point (across every layer) to a canvas-pixel
  // position, or null if nothing plotted is within maxPixelDist.
  // canvasEl isn't HiDPI-scaled here (see resize() - width/height are
  // set straight from clientWidth/clientHeight), so a caller can pass
  // plain CSS-pixel mouse coordinates straight through unconverted.
  function findNearestPoint(canvasX, canvasY, maxPixelDist = 20) {
    if (!lastProjection) return null;
    const { ref, metresPerPx, cx, cy } = lastProjection;
    let best = null;
    let bestDistPx = maxPixelDist;
    for (const name in layers) {
      for (const p of layers[name].points) {
        const off = offsetMetres(p.lat, p.lon, ref);
        const px = cx + off.east / metresPerPx;
        const py = cy - off.north / metresPerPx;
        const d = Math.hypot(px - canvasX, py - canvasY);
        if (d < bestDistPx) { bestDistPx = d; best = { layer: name, point: p }; }
      }
    }
    return best;
  }

  // For clicks: like findNearestPoint, but also line vertices
  // (style.lines) and cells (style.cells, when the click is inside one),
  // and the layer drawn on top (style.zIndex) wins - what you see is what
  // you click; within a layer, the nearest. Image layers are skipped.
  function findNearestThing(canvasX, canvasY, maxPixelDist = 12) {
    if (!lastProjection) return null;
    const { ref, metresPerPx, cx, cy } = lastProjection;
    let best = null, bestZ = -Infinity, bestD = Infinity;
    for (const name in layers) {
      const { points, style } = layers[name];
      if (style.image) continue;
      const z = style.zIndex || 0;
      if (z < bestZ) continue;
      const consider = (p, hit, cellHalfPx = 0) => {
        const off = offsetMetres(p.lat, p.lon, ref);
        const dx = cx + off.east / metresPerPx - canvasX, dy = cy - off.north / metresPerPx - canvasY;
        let d = Math.hypot(dx, dy);
        if (cellHalfPx) {
          const h = Math.max(cellHalfPx, 2);
          if (Math.abs(dx) > h || Math.abs(dy) > h) return;
          d = 0;
        } else if (d > maxPixelDist) return;
        if (z > bestZ || d < bestD) { best = hit; bestZ = z; bestD = d; }
      };
      for (const p of points) consider(p, { layer: name, kind: "point", point: p });
      for (const line of style.lines || []) for (const p of line) consider(p, { layer: name, kind: "line", point: p, line });
      if (style.cells) {
        const halfPx = (style.cells.size_m || 0.1) / 2 / metresPerPx;
        for (const p of style.cells.items || []) consider(p, { layer: name, kind: "cell", point: p }, halfPx);
      }
    }
    return best;
  }

  function onClick(callback) {
    canvasEl.addEventListener("pointerup", (e) => {
      if (Math.hypot(e.clientX - downX, e.clientY - downY) > 5) return;   // that was a drag
      const rect = canvasEl.getBoundingClientRect();
      callback(findNearestThing(e.clientX - rect.left, e.clientY - rect.top));
    });
  }

  // callback receives {layer, point} for the nearest plotted point
  // within range of the mouse, or null when the mouse isn't near
  // anything plotted (including on mouseleave).
  function onHover(callback) {
    canvasEl.addEventListener("mousemove", (e) => {
      const rect = canvasEl.getBoundingClientRect();
      callback(findNearestPoint(e.clientX - rect.left, e.clientY - rect.top));
    });
    canvasEl.addEventListener("mouseleave", () => callback(null));
  }

  window.addEventListener("resize", resize);

  return { setLayer, setCurrent, setCenter, setZoom, resize, draw, onHover, onClick };
}
