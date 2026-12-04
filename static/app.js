// Cart Navigation UI (draft). Talks to the Flask backend over plain JSON polling.
(() => {
  const $ = (id) => document.getElementById(id);
  const canvas = $("map");
  const ctx = canvas.getContext("2d");
  const ACTIVE = new Set(["NAVIGATING", "WAITING_OBSTACLE", "SETTLING"]);
  const TONE = {
    IDLE: "", PROPOSED: "tone-busy", NAVIGATING: "tone-busy", WAITING_OBSTACLE: "tone-warn",
    SETTLING: "tone-busy", PARKED: "tone-ok", ACCEPTED_WITH_ERROR: "tone-warn", BLOCKED: "tone-err",
    CANCELED: "", STOPPED: "tone-warn", FAILED: "tone-err",
  };

  let MAP = null, CFG = null, mapImg = null, S = null;
  let view = { scale: 1, ox: 0, oy: 0, w: 0, h: 0, c: 1, s: 0 };
  let bounds = null;              // rect of the known part of the map, in rotated view coordinates (u, v)
  let drag = null;                // {id, sx, sy, cx, cy} while choosing a destination
  let pending = false;            // waiting for a proposal from the backend
  // Camera: zoom is relative to "whole map fits"; (cu, cv) is the view coordinate at the canvas centre.
  const cam = { zoom: 1, cu: 0, cv: 0, fit: 1, follow: false };
  const MAX_PX_PER_M = 300;       // most zoomed in: 1 m = 300 px
  const MIN_ZOOM = 0.8;           // a little smaller than "fit", so edges are easy to see
  let taskKey = "", logSeq = -1;
  const colors = {};

  // ---------- helpers ----------
  const deg = (r) => (r * 180 / Math.PI);
  const fmtDeg = (r) => `${((deg(r) + 540) % 360 - 180).toFixed(0)}°`;
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

  function readColors() {
    const cs = getComputedStyle(document.documentElement);
    for (const k of ["text", "muted", "border", "accent", "map-free", "map-occ", "map-unk", "grid", "box", "spot", "moved", "bad", "panel"]) {
      colors[k] = cs.getPropertyValue("--" + k).trim();
    }
  }
  function hexRgb(h) {
    const m = h.replace("#", "");
    return [0, 2, 4].map((i) => parseInt(m.slice(i, i + 2), 16));
  }

  async function post(path, body) {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) });
    const j = await r.json().catch(() => ({}));
    if (!r.ok) throw new Error(j.error || r.statusText);
    return j;
  }
  function toast(msg) {
    const t = $("toast");
    t.textContent = msg; t.hidden = false;
    clearTimeout(toast.timer);
    toast.timer = setTimeout(() => { t.hidden = true; }, 5000);
  }

  // ---------- map ----------
  function buildMapImage() {
    const { width: w, height: h } = MAP;
    const off = document.createElement("canvas");
    off.width = w; off.height = h;
    const c = off.getContext("2d");
    const img = c.createImageData(w, h);
    const free = hexRgb(colors["map-free"]), occ = hexRgb(colors["map-occ"]), unk = hexRgb(colors["map-unk"]);
    for (let j = 0; j < h; j++) {
      for (let i = 0; i < w; i++) {
        const v = MAP.cells[j * w + i];
        const col = v === 255 ? unk : (v >= 50 ? occ : free);
        const p = ((h - 1 - j) * w + i) * 4;
        img.data[p] = col[0]; img.data[p + 1] = col[1]; img.data[p + 2] = col[2]; img.data[p + 3] = 255;
      }
    }
    c.putImageData(img, 0, 0);
    mapImg = off;
  }

  // The map is shown rotated by MAP.view_rotation so its longest wall sits horizontally at the
  // bottom. (u, v) are rotated "view" coordinates; world (x, y) stays the ROS map frame.
  const toUV = (x, y) => [view.c * x - view.s * y, view.s * x + view.c * y];
  const fromUV = (u, v) => [view.c * u + view.s * v, -view.s * u + view.c * v];

  function knownBounds() {
    const { width: w, height: h, resolution: r, origin } = MAP;
    let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity;
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) {
      if (MAP.cells[j * w + i] === 255) continue;
      const [u, v] = toUV(origin[0] + (i + 0.5) * r, origin[1] + (j + 0.5) * r);
      if (u < u0) u0 = u; if (u > u1) u1 = u; if (v < v0) v0 = v; if (v > v1) v1 = v;
    }
    if (u0 === Infinity) {
      const [cu, cv] = toUV(origin[0] + w * r / 2, origin[1] + h * r / 2), half = Math.hypot(w, h) * r / 2;
      return { x0: cu - half, y0: cv - half, x1: cu + half, y1: cv + half };
    }
    const m = 0.8;
    return { x0: u0 - m, y0: v0 - m, x1: u1 + m, y1: v1 + m };
  }

  function resize() {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    view.w = rect.width; view.h = rect.height;
    if (!bounds) return;
    cam.fit = Math.min(rect.width / (bounds.x1 - bounds.x0), rect.height / (bounds.y1 - bounds.y0));
    applyCam();
  }

  // ---------- zoom and pan ----------
  const maxZoom = () => Math.max(1, MAX_PX_PER_M / cam.fit);
  function applyCam() {
    if (cam.follow && S) [cam.cu, cam.cv] = toUV(S.robot.x, S.robot.y);
    cam.zoom = Math.min(maxZoom(), Math.max(MIN_ZOOM, cam.zoom));
    cam.cu = Math.min(bounds.x1, Math.max(bounds.x0, cam.cu));   // keep the map on screen
    cam.cv = Math.min(bounds.y1, Math.max(bounds.y0, cam.cv));
    view.scale = cam.fit * cam.zoom;
    view.ox = view.w / 2 - (cam.cu - bounds.x0) * view.scale;
    view.oy = view.h / 2 - (bounds.y1 - cam.cv) * view.scale;
  }
  const s2uv = (px, py) => [bounds.x0 + (px - view.ox) / view.scale, bounds.y1 - (py - view.oy) / view.scale];
  function zoomAt(px, py, factor) {
    if (cam.follow) { cam.zoom *= factor; applyCam(); return; }   // following: zoom about the cart
    const [u, v] = s2uv(px, py);
    cam.zoom *= factor; applyCam();
    const [u2, v2] = s2uv(px, py);                                 // keep the point under the cursor fixed
    cam.cu += u - u2; cam.cv += v - v2; applyCam();
  }
  function panBy(dx, dy) {
    setFollow(false);
    cam.cu -= dx / view.scale; cam.cv += dy / view.scale; applyCam();
  }
  function fitView() {
    setFollow(false);
    cam.zoom = 1; cam.cu = (bounds.x0 + bounds.x1) / 2; cam.cv = (bounds.y0 + bounds.y1) / 2; applyCam();
  }
  function setFollow(on) {
    cam.follow = on;
    $("zFollow").setAttribute("aria-pressed", String(on));
    // following on a big map: zoom in so about 8 m fits across the shorter side of the view
    if (on) cam.zoom = Math.max(cam.zoom, Math.min(view.w, view.h) / 8 / cam.fit);
    if (bounds) applyCam();
  }

  const w2s = (x, y) => {
    const [u, v] = toUV(x, y);
    return [view.ox + (u - bounds.x0) * view.scale, view.oy + (bounds.y1 - v) * view.scale];
  };
  const s2w = (px, py) => fromUV(...s2uv(px, py));

  // ---------- drawing ----------
  function poly(pose, pts) {
    const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
    ctx.beginPath();
    pts.forEach(([px, py], k) => {
      const [sx, sy] = w2s(pose.x + c * px - s * py, pose.y + s * px + c * py);
      k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy);
    });
    ctx.closePath();
  }
  function arrow(x0, y0, x1, y1, color, width = 2) {
    const a = Math.atan2(y1 - y0, x1 - x0), L = 9;
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width;
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x1, y1);
    ctx.lineTo(x1 - L * Math.cos(a - 0.45), y1 - L * Math.sin(a - 0.45));
    ctx.lineTo(x1 - L * Math.cos(a + 0.45), y1 - L * Math.sin(a + 0.45));
    ctx.closePath(); ctx.fill();
  }
  function headingArrow(pose, color) {
    const front = CFG.footprint[0][0];
    const [x0, y0] = w2s(pose.x, pose.y);
    const [x1, y1] = w2s(pose.x + Math.cos(pose.yaw) * (front + 0.35), pose.y + Math.sin(pose.yaw) * (front + 0.35));
    arrow(x0, y0, x1, y1, color, 2);
  }

  // grid spacing and scale-bar length adapt to the zoom (1 m lines when zoomed in, 10 m on big maps)
  const NICE = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100];
  function drawGrid() {
    const step = NICE.find((m) => m >= 1 && m * view.scale >= 16) || 100;
    const [ua] = s2uv(0, 0), [ub] = s2uv(view.w, 0), [, va] = s2uv(0, view.h), [, vb] = s2uv(0, 0);
    ctx.strokeStyle = colors.grid; ctx.lineWidth = 1;
    ctx.beginPath();
    for (let u = Math.ceil(ua / step) * step; u <= ub; u += step) { const sx = view.ox + (u - bounds.x0) * view.scale; ctx.moveTo(sx, 0); ctx.lineTo(sx, view.h); }
    for (let v = Math.ceil(va / step) * step; v <= vb; v += step) { const sy = view.oy + (bounds.y1 - v) * view.scale; ctx.moveTo(0, sy); ctx.lineTo(view.w, sy); }
    ctx.stroke();
  }
  function drawScale() {
    const m = [...NICE].reverse().find((n) => n * view.scale <= 140) || NICE[0];
    const px = m * view.scale, x = view.w - 20 - px, y = view.h - 18;
    ctx.strokeStyle = colors.text; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(x, y - 4); ctx.lineTo(x, y); ctx.lineTo(x + px, y); ctx.lineTo(x + px, y - 4); ctx.stroke();
    ctx.fillStyle = colors.text; ctx.font = "12px system-ui, sans-serif"; ctx.textAlign = "center";
    ctx.fillText(m < 1 ? `${Math.round(m * 100)} cm` : `${m} m`, x + px / 2, y - 7);
  }

  function draw() {
    requestAnimationFrame(draw);
    if (!MAP || !mapImg || !CFG) return;
    applyCam();
    ctx.clearRect(0, 0, view.w, view.h);
    ctx.fillStyle = colors["map-unk"]; ctx.fillRect(0, 0, view.w, view.h);
    ctx.imageSmoothingEnabled = false;
    {
      // image pixel (i, row) -> its top-left corner in world -> screen, as one affine transform
      const k = view.scale, c = view.c, s = view.s, res = MAP.resolution;
      const mx = MAP.origin[0], myTop = MAP.origin[1] + MAP.height * res;
      ctx.save();
      ctx.transform(k * c * res, -k * s * res, k * s * res, k * c * res,
        view.ox + k * (c * mx - s * myTop - bounds.x0),
        view.oy + k * (bounds.y1 - s * mx - c * myTop));
      ctx.drawImage(mapImg, 0, 0);
      ctx.restore();
    }
    drawGrid();
    if (!S) return;

    // temporary obstacles
    ctx.fillStyle = colors.box;
    for (const [x0, y0, x1, y1] of S.boxes) {
      const [a, b] = w2s(x0, y1), [c, d] = w2s(x1, y0);
      ctx.fillRect(a, b, c - a, d - b);
    }

    // path
    if (S.path && S.path.length > 1) {
      ctx.strokeStyle = colors.accent; ctx.lineWidth = 3; ctx.globalAlpha = 0.85;
      ctx.setLineDash(S.active ? [] : [8, 6]);
      ctx.beginPath();
      S.path.forEach(([x, y], k) => { const [sx, sy] = w2s(x, y); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
      ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
    }

    // parking spot (suggested or active goal)
    const p = S.proposal;
    const spot = S.active ? S.goal : (p && p.pose);
    if (spot) {
      const tone = (p && p.reason === "moved") ? colors.moved : colors.spot;
      const showTurn = !S.active || S.phase === "Aligning heading";
      if (showTurn) {
        const [cx, cy] = w2s(spot.x, spot.y);
        ctx.strokeStyle = (p && !p.rotation_clear) ? colors.bad : colors.muted;
        ctx.globalAlpha = 0.7; ctx.lineWidth = 1; ctx.setLineDash([3, 4]);
        ctx.beginPath(); ctx.arc(cx, cy, CFG.rot_radius * view.scale, 0, Math.PI * 2); ctx.stroke();
        ctx.setLineDash([]); ctx.globalAlpha = 1;
      }
      poly(spot, CFG.footprint);
      ctx.fillStyle = tone; ctx.globalAlpha = 0.14; ctx.fill(); ctx.globalAlpha = 1;
      ctx.strokeStyle = tone; ctx.lineWidth = 2; ctx.setLineDash([7, 5]); ctx.stroke(); ctx.setLineDash([]);
      headingArrow(spot, tone);
    }

    // operator's chosen point
    const t = p && p.target;
    if (t && !S.active) {
      const [sx, sy] = w2s(t.x, t.y);
      ctx.strokeStyle = colors.text; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(sx, sy, 6, 0, Math.PI * 2); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(sx - 10, sy); ctx.lineTo(sx + 10, sy); ctx.moveTo(sx, sy - 10); ctx.lineTo(sx, sy + 10); ctx.stroke();
      if (t.yaw !== null) {
        const [ex, ey] = w2s(t.x + Math.cos(t.yaw) * 0.8, t.y + Math.sin(t.yaw) * 0.8);
        arrow(sx, sy, ex, ey, colors.text, 2);
      }
    }

    // cart
    const r = S.robot;
    poly(r, CFG.footprint);
    ctx.fillStyle = colors.accent; ctx.globalAlpha = 0.25; ctx.fill(); ctx.globalAlpha = 1;
    ctx.strokeStyle = colors.accent; ctx.lineWidth = 2; ctx.stroke();
    const f = CFG.footprint[0][0];
    poly(r, [[f - 0.05, 0], [f - 0.32, 0.2], [f - 0.32, -0.2]]);
    ctx.fillStyle = colors.accent; ctx.fill();
    for (const [lx, ly] of CFG.lidars) {
      const c = Math.cos(r.yaw), s = Math.sin(r.yaw);
      const [sx, sy] = w2s(r.x + c * lx - s * ly, r.y + s * lx + c * ly);
      ctx.fillStyle = colors.text;
      ctx.beginPath(); ctx.arc(sx, sy, Math.max(2, 0.04 * view.scale), 0, Math.PI * 2); ctx.fill();
    }
    const [bx, by] = w2s(r.x, r.y);
    ctx.fillStyle = colors.panel; ctx.strokeStyle = colors.accent; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(bx, by, 3.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    if ((CFG.footprint[0][0] - CFG.footprint[2][0]) * view.scale < 18) {   // cart only a few pixels: ring it
      ctx.beginPath(); ctx.arc(bx, by, 11, 0, Math.PI * 2); ctx.stroke();
    }

    // destination being chosen
    if (drag) {
      ctx.strokeStyle = colors.text; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(drag.sx, drag.sy, 6, 0, Math.PI * 2); ctx.stroke();
      if (Math.hypot(drag.cx - drag.sx, drag.cy - drag.sy) > 14) arrow(drag.sx, drag.sy, drag.cx, drag.cy, colors.text, 2);
    }
    drawScale();
  }

  // ---------- map input ----------
  // One finger / left button: choose a destination (drag to set the heading).
  // Two fingers: pinch to zoom and move to pan. Mouse: wheel zooms, right or middle button drag pans.
  // While the map is locked (cart moving), a one-finger / left drag pans instead.
  function local(e) { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }
  const pts = new Map();          // active pointers: id -> [x, y]
  let pan = null;                 // {id, x, y} while panning with one pointer
  let pinch = null;               // {d, mx, my} while two pointers are down
  let ignoreUntilUp = false;      // after a pinch, wait until every finger lifts
  const canChoose = () => S && !S.active && !pending;

  function pinchState() {
    const [[ax, ay], [bx, by]] = [...pts.values()];
    return { d: Math.hypot(bx - ax, by - ay) || 1, mx: (ax + bx) / 2, my: (ay + by) / 2 };
  }
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  canvas.addEventListener("pointerdown", (e) => {
    if (!bounds) return;
    const [x, y] = local(e);
    pts.set(e.pointerId, [x, y]);
    try { canvas.setPointerCapture(e.pointerId); } catch (_) { /* pointer already gone */ }
    if (pts.size === 2) {               // second finger: cancel the tap, start pinch/pan
      drag = null; pan = null; pinch = pinchState(); ignoreUntilUp = true;
      return;
    }
    if (pts.size > 2 || ignoreUntilUp) return;
    if (e.button === 1 || e.button === 2 || !canChoose()) {
      pan = { id: e.pointerId, x, y }; canvas.classList.add("panning");
    } else {
      drag = { id: e.pointerId, sx: x, sy: y, cx: x, cy: y };
    }
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!pts.has(e.pointerId)) return;
    const [x, y] = local(e);
    pts.set(e.pointerId, [x, y]);
    if (pinch && pts.size === 2) {
      const now = pinchState();
      zoomAt(now.mx, now.my, now.d / pinch.d);
      panBy(now.mx - pinch.mx, now.my - pinch.my);
      pinch = now;
    } else if (pan && pan.id === e.pointerId) {
      panBy(x - pan.x, y - pan.y); pan.x = x; pan.y = y;
    } else if (drag && drag.id === e.pointerId) {
      [drag.cx, drag.cy] = [x, y];
    }
  });
  function endPointer(e) {
    pts.delete(e.pointerId);
    if (pts.size < 2) pinch = null;
    if (pan && pan.id === e.pointerId) { pan = null; canvas.classList.remove("panning"); }
    if (pts.size === 0) ignoreUntilUp = false;
  }
  canvas.addEventListener("pointercancel", (e) => { endPointer(e); drag = null; });
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    if (!bounds) return;
    const [x, y] = local(e);
    // trackpad pinch arrives as ctrl+wheel with small deltas; a mouse wheel notch is about 100
    const k = e.ctrlKey ? 0.01 : 0.0015;
    const dy = e.deltaMode === 1 ? e.deltaY * 33 : e.deltaY;
    zoomAt(x, y, Math.exp(-dy * k));
  }, { passive: false });

  canvas.addEventListener("pointerup", async (e) => {
    endPointer(e);
    if (!drag || drag.id !== e.pointerId) return;
    const d = drag; drag = null;
    if (!canChoose()) return;
    const [wx, wy] = s2w(d.sx, d.sy);
    let yaw = null;
    if (Math.hypot(d.cx - d.sx, d.cy - d.sy) > 14) {
      const [ex, ey] = s2w(d.cx, d.cy);
      yaw = Math.atan2(ey - wy, ex - wx);
    }
    pending = true; renderTask(true);
    try { await post("/api/propose", { x: wx, y: wy, yaw }); }
    catch (err) { toast(err.message); }
    finally { pending = false; taskKey = ""; }
  });

  // ---------- panel ----------
  function kvRows(rows) {
    return `<dl class="kv">${rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("")}</dl>`;
  }
  const IDLE_HELP = `<p class="muted">Tap a spot on the map. Drag before releasing to choose which way the cart should face.</p>`;

  function renderTask(force) {
    const key = [S && S.state, S && S.proposal && S.proposal.id, S && S.result && S.result.pos_err_cm, pending].join("|");
    if (!force && key === taskKey) return;
    taskKey = key;
    const el = $("taskCard");
    if (pending) { el.innerHTML = `<h3><span class="spinner"></span>Checking the spot…</h3><p class="muted">Looking for a place where the whole cart fits.</p>`; return; }
    if (!S) { el.innerHTML = `<h3>Connecting…</h3>`; return; }
    const p = S.proposal;
    let h = "";
    switch (S.state) {
      case "PROPOSED": {
        const badge = { clear: ["ok", "Spot is clear"], moved: ["warn", "Spot adjusted"], unreachable: ["err", "No spot available"] }[p.reason];
        h = `<span class="badge ${badge[0]}">${badge[1]}</span><h3>Confirm destination</h3><p>${esc(p.message)}</p>`;
        if (p.pose) {
          h += kvRows([
            ["Parking spot", `${p.pose.x.toFixed(2)}, ${p.pose.y.toFixed(2)} m`],
            ["Facing", fmtDeg(p.pose.yaw)],
            ["Moved from your point", `${p.offset_m.toFixed(2)} m`],
            ["Turn in place there", p.rotation_clear ? "Room to turn" : "Not enough room — heading is set on the way in"],
          ]);
          h += `<div class="row"><button class="btn primary" data-act="go">Go</button><button class="btn" data-act="cancel">Cancel</button></div>`;
        } else {
          h += `<div class="row"><button class="btn primary" data-act="cancel">Choose again</button></div>`;
        }
        break;
      }
      case "NAVIGATING":
      case "SETTLING":
        h = `<span class="badge busy">${esc(S.label)}</span><h3 id="phase">${esc(S.phase || "Driving")}</h3>
             <div class="progress"><i id="prog"></i></div>
             <p class="muted">Remaining: <b id="remain">—</b></p>
             <div class="row"><button class="btn" data-act="cancel">Cancel trip</button></div>`;
        break;
      case "WAITING_OBSTACLE":
        h = `<span class="badge warn">Waiting</span><h3>Parking spot is occupied</h3>
             <p>Something is in the parking spot. The cart has stopped and will continue when it clears.</p>
             <p class="muted">Giving up in <b id="waitLeft">—</b> s</p>
             <div class="row"><button class="btn" data-act="cancel">Cancel trip</button></div>`;
        break;
      case "BLOCKED":
        h = `<span class="badge err">Blocked</span><h3>Parking spot blocked</h3><p>${esc(S.message)}</p>
             <div class="row"><button class="btn primary" data-act="again">Find another spot</button><button class="btn" data-act="cancel">Cancel</button></div>`;
        break;
      case "PARKED":
      case "ACCEPTED_WITH_ERROR": {
        const ok = S.state === "PARKED";
        h = `<span class="badge ${ok ? "ok" : "warn"}">${ok ? "Parked" : "Parked with offset"}</span>
             <h3>${ok ? "Arrived" : "Stopped near the spot"}</h3>
             ${S.result ? kvRows([["Position error", `${S.result.pos_err_cm} cm`], ["Heading error", `${S.result.yaw_err_deg}°`]]) : ""}
             ${ok ? "" : `<p class="muted">The cart stops instead of making many small corrections.</p>`}
             ${IDLE_HELP}`;
        break;
      }
      case "CANCELED":
      case "STOPPED":
      case "FAILED":
        h = `<span class="badge ${S.state === "FAILED" ? "err" : "warn"}">${esc(S.label)}</span><h3>${esc(S.message)}</h3>${IDLE_HELP}`;
        break;
      default:
        h = `<h3>Choose a destination</h3>${IDLE_HELP}`;
    }
    el.innerHTML = h;
  }

  $("taskCard").addEventListener("click", async (e) => {
    const act = e.target.closest("[data-act]")?.dataset.act;
    if (!act) return;
    try {
      if (act === "go") await post("/api/confirm", { id: S.proposal.id });
      if (act === "cancel") await post("/api/cancel");
      if (act === "again" && S.proposal) {
        const t = S.proposal.target;
        pending = true; renderTask(true);
        try { await post("/api/propose", { x: t.x, y: t.y, yaw: t.yaw }); } finally { pending = false; taskKey = ""; }
      }
    } catch (err) { toast(err.message); }
  });
  $("stopBtn").addEventListener("click", () => post("/api/stop").catch((err) => toast(err.message)));
  const zoomCentre = (f) => { if (bounds) zoomAt(view.w / 2, view.h / 2, f); };
  $("zIn").addEventListener("click", () => zoomCentre(1.5));
  $("zOut").addEventListener("click", () => zoomCentre(1 / 1.5));
  $("zFit").addEventListener("click", () => { if (bounds) fitView(); });
  $("zFollow").addEventListener("click", () => setFollow(!cam.follow));
  document.addEventListener("keydown", (e) => {
    if (!bounds || e.metaKey || e.ctrlKey || e.altKey || /INPUT|TEXTAREA|SELECT/.test(e.target.tagName)) return;
    const k = e.key, P = 60;
    if (k === "+" || k === "=") zoomCentre(1.5);
    else if (k === "-" || k === "_") zoomCentre(1 / 1.5);
    else if (k === "0") fitView();
    else if (k === "f" || k === "F") setFollow(!cam.follow);
    else if (k === "ArrowLeft") panBy(P, 0);
    else if (k === "ArrowRight") panBy(-P, 0);
    else if (k === "ArrowUp") panBy(0, P);
    else if (k === "ArrowDown") panBy(0, -P);
    else return;
    e.preventDefault();
  });
  document.querySelectorAll("[data-sim]").forEach((b) => b.addEventListener("click", () =>
    post(`/api/sim/${b.dataset.sim}`).catch((err) => toast(err.message))));

  function updateLive() {
    const chip = $("stateChip");
    chip.textContent = S.label;
    chip.className = "chip " + (TONE[S.state] || "");
    const r = S.robot;
    $("kvPos").textContent = `${r.x.toFixed(2)}, ${r.y.toFixed(2)} m`;
    $("kvYaw").textContent = fmtDeg(r.yaw);
    $("kvSpeed").textContent = `${Math.abs(r.v).toFixed(2)} m/s · ${deg(Math.abs(r.w)).toFixed(0)}°/s`;
    if ($("remain")) $("remain").textContent = S.remaining > 0 ? `${S.remaining.toFixed(1)} m` : (S.phase || "—");
    if ($("phase")) $("phase").textContent = S.phase || "Driving";
    if ($("prog")) $("prog").style.width = S.total > 0 ? `${Math.max(0, Math.min(100, 100 * (1 - S.remaining / S.total)))}%` : "0%";
    if ($("waitLeft") && S.wait_left !== null) $("waitLeft").textContent = S.wait_left.toFixed(0);
    canvas.classList.toggle("locked", S.active);
    $("mapHint").textContent = S.active
      ? "Cart is moving: drag to look around · Cancel or STOP to interrupt"
      : "Tap to choose a destination · drag to set heading · scroll or pinch to zoom · right-drag or two fingers to pan";
    if (S.log_seq !== logSeq) {
      logSeq = S.log_seq;
      $("log").innerHTML = S.log.map((l) => `<li><time>${l.t}</time><span class="${l.level}">${esc(l.text)}</span></li>`).join("");
    }
  }

  function setConn(on) {
    $("conn").classList.toggle("on", on);
    $("connText").textContent = on ? "Connected" : "Connection lost";
  }

  async function poll() {
    try {
      const r = await fetch("/api/state", { cache: "no-store" });
      S = await r.json();
      if (MAP && S.map_id && MAP.map_id && S.map_id !== MAP.map_id) {
        // the server restarted, maybe with another map: positions would not match the drawn map
        location.reload();
        return;
      }
      setConn(true);
      renderTask(false);
      updateLive();
    } catch (e) {
      setConn(false);
    } finally {
      setTimeout(poll, 150);
    }
  }

  async function init() {
    readColors();
    renderTask(true);
    [MAP, CFG] = await Promise.all([fetch("/api/map").then((r) => r.json()), fetch("/api/config").then((r) => r.json())]);
    MAP.cells = Uint8Array.from(atob(MAP.data_b64), (c) => c.charCodeAt(0));
    const rot = MAP.view_rotation || 0;
    view.c = Math.cos(rot); view.s = Math.sin(rot);
    bounds = knownBounds();
    cam.cu = (bounds.x0 + bounds.x1) / 2; cam.cv = (bounds.y0 + bounds.y1) / 2;
    buildMapImage();
    new ResizeObserver(resize).observe(canvas);
    resize();
    window.matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => { readColors(); buildMapImage(); });
    poll();
    requestAnimationFrame(draw);
  }
  init().catch((e) => { setConn(false); toast("Could not load the map: " + e.message); });
})();
