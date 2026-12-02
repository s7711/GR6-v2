// Reusable jog joystick widget: drag to send {left_mps, right_mps} to
// postUrl at a fixed repeat rate while held, one explicit zero on
// release. Built independently twice already (drive/home.html,
// navigate/create-path.html) before being promoted here once navigate
// needed a second and third consumer (Run, Edit map) — see
// ui-style.md's shared-asset-promotion convention (geomap.js's own
// history is the precedent for this).
//
// Usage:
//   <div id="joystick" style="touch-action: none; width: 200px; height: 200px; ...; position: relative;">
//     <div id="joystick-thumb" style="width: 50px; height: 50px; border-radius: 50%; position: absolute; pointer-events: none;"></div>
//   </div>
//   createJoystick(document.getElementById("joystick"), document.getElementById("joystick-thumb"), {
//     postUrl: "/jog/manual", maxSpeedMps: 0.8,
//   });

function createJoystick(joystickEl, thumbEl, options) {
  const postUrl = options.postUrl;
  const maxSpeedMps = options.maxSpeedMps;
  const repeatMs = options.repeatMs || 150;  // well inside the Pico's 500 ms SV timeout
  // Usable travel: half the joystick's own size, minus half the thumb's
  // (so the thumb's edge stays inside the joystick at full deflection) —
  // computed from actual element sizes rather than a magic constant per
  // page, so this works regardless of how big a given page draws it.
  const radius = (joystickEl.clientWidth - thumbEl.clientWidth) / 2;

  let dragging = false;
  let vector = { x: 0, y: 0 };
  let repeatTimer = null;

  function sendManual(x, y) {
    const forward = -y * maxSpeedMps;
    // Turning right means the right (inside) wheel slows down and the
    // left (outside) wheel speeds up — see drive/templates/pages/home.html,
    // where the inverted version of this was a real bug confirmed on
    // hardware.
    const turn = x * maxSpeedMps;
    fetch(postUrl, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ left_mps: forward + turn, right_mps: forward - turn }),
    });
  }

  function setThumb(x, y) {
    thumbEl.style.left = `${(joystickEl.clientWidth - thumbEl.clientWidth) / 2 + x * radius}px`;
    thumbEl.style.top = `${(joystickEl.clientHeight - thumbEl.clientHeight) / 2 + y * radius}px`;
  }
  setThumb(0, 0);

  function updateFromEvent(evt) {
    const rect = joystickEl.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    let x = (evt.clientX - cx) / radius;
    let y = (evt.clientY - cy) / radius;
    const mag = Math.hypot(x, y);
    if (mag > 1) { x /= mag; y /= mag; }
    vector = { x, y };
    setThumb(x, y);
  }

  joystickEl.addEventListener("pointerdown", (evt) => {
    dragging = true;
    joystickEl.setPointerCapture(evt.pointerId);
    joystickEl.style.cursor = "grabbing";
    updateFromEvent(evt);
    sendManual(vector.x, vector.y); // send once immediately, so the response feels instant
    repeatTimer = setInterval(() => sendManual(vector.x, vector.y), repeatMs);
  });

  joystickEl.addEventListener("pointermove", (evt) => {
    if (dragging) updateFromEvent(evt);
  });

  function stopJogging() {
    if (!dragging) return;
    dragging = false;
    joystickEl.style.cursor = "grab";
    clearInterval(repeatTimer);
    vector = { x: 0, y: 0 };
    setThumb(0, 0);
    sendManual(0, 0); // one explicit stop — releasing the joystick means "stop now," not "coast until the hold lapses"
  }
  joystickEl.addEventListener("pointerup", stopJogging);
  joystickEl.addEventListener("pointercancel", stopJogging);
}


// --- Jog pad (2026-11-30) -------------------------------------------
//
// Replaces the joystick on the jobs/missions/navigate pages (drive's own
// page keeps its raw joystick, for when there's no position fix). Each
// wedge is a small definite move - "go 50 cm, a bit to the right", or
// "turn 45 deg left on the spot" - which navigate drives with the normal
// path follower (see navigate/jog_move.py). Hold to move; let go and it
// stops where it is; keep holding and it stops when it gets there.
//
// Rings, centre outwards: 10 cm, 20 cm, 50 cm, 1 m ahead, or turns of
// 20, 45, 90, 180 deg in the side wedges. Forward wedges: straight
// (within 15 deg of the nose), "a bit" (15-30, aims 20 deg off) and
// "more" (30-45, aims 35 deg off). The back wedge (135-225) reverses
// straight back the same distances, slowly, holding the heading
// (2026-12-02).
//
// Usage:
//   <div id="jog-pad"></div>
//   createJogPad(document.getElementById("jog-pad"), { moveUrl: "/jog/move", releaseUrl: "/jog/release" });

function createJogPad(containerEl, options) {
  const moveUrl = options.moveUrl || "/jog/move";
  const releaseUrl = options.releaseUrl || "/jog/release";
  const repeatMs = options.repeatMs || 150;  // navigate stops a move 0.5 s after the repeats stop
  const size = options.size || 240;
  const c = size / 2;
  const ringEdges = [0.16, 0.42, 0.62, 0.80, 0.98].map((f) => f * c);
  const distances = [0.1, 0.2, 0.5, 1.0];
  const distanceLabels = ["10", "20", "50", "1m"];
  const turns = [20, 45, 90, 180];
  const sectors = [
    // [from, to] degrees clockwise from the nose, and what the wedge does
    { from: -15, to: 15, bearing: 0 },
    { from: 15, to: 30, bearing: 20 },
    { from: 30, to: 45, bearing: 35 },
    { from: -30, to: -15, bearing: -20 },
    { from: -45, to: -30, bearing: -35 },
    { from: 45, to: 135, turn: 1 },
    { from: -135, to: -45, turn: -1 },
    { from: 135, to: 225, back: true },
  ];

  const svgNS = "http://www.w3.org/2000/svg";
  const svg = document.createElementNS(svgNS, "svg");
  svg.setAttribute("width", size);
  svg.setAttribute("height", size);
  svg.setAttribute("viewBox", `0 0 ${size} ${size}`);
  svg.style.touchAction = "none";
  svg.style.userSelect = "none";
  containerEl.appendChild(svg);
  const statusEl = document.createElement("div");
  statusEl.className = "small mt-1";
  statusEl.textContent = "Hold a segment to move, let go to stop";
  containerEl.appendChild(statusEl);

  const pt = (r, deg) => {
    const a = (deg * Math.PI) / 180;
    return [c + r * Math.sin(a), c - r * Math.cos(a)];
  };
  function wedgePath(r1, r2, a1, a2) {
    const [x1, y1] = pt(r2, a1), [x2, y2] = pt(r2, a2), [x3, y3] = pt(r1, a2), [x4, y4] = pt(r1, a1);
    const large = a2 - a1 > 180 ? 1 : 0;
    return `M${x1},${y1} A${r2},${r2} 0 ${large} 1 ${x2},${y2} L${x3},${y3} A${r1},${r1} 0 ${large} 0 ${x4},${y4} Z`;
  }
  function addText(x, y, text) {
    const t = document.createElementNS(svgNS, "text");
    t.setAttribute("x", x);
    t.setAttribute("y", y);
    t.setAttribute("text-anchor", "middle");
    t.setAttribute("dominant-baseline", "central");
    t.setAttribute("font-size", "10");
    t.style.fill = "var(--bs-body-color)";
    t.style.pointerEvents = "none";
    t.textContent = text;
    svg.appendChild(t);
  }

  // Background disc (shows through the gaps between wedges) and the robot's nose.
  const bg = document.createElementNS(svgNS, "circle");
  bg.setAttribute("cx", c);
  bg.setAttribute("cy", c);
  bg.setAttribute("r", ringEdges[4]);
  bg.style.fill = "var(--bs-secondary-bg)";
  bg.style.stroke = "var(--bs-border-color)";
  svg.appendChild(bg);

  const wedges = [];
  for (const s of sectors) {
    for (let ring = 0; ring < 4; ring++) {
      const p = document.createElementNS(svgNS, "path");
      p.setAttribute("d", wedgePath(ringEdges[ring], ringEdges[ring + 1], s.from, s.to));
      p.style.fill = "var(--bs-tertiary-bg)";
      p.style.stroke = "var(--bs-border-color)";
      p.style.cursor = "pointer";
      const move = s.turn
        ? { kind: "turn", angle_deg: s.turn * turns[ring] }
        : s.back
        ? { kind: "back", distance_m: distances[ring] }
        : { kind: "go", distance_m: distances[ring], bearing_deg: s.bearing };
      const distanceText = distanceLabels[ring] === "1m" ? "1 m" : distanceLabels[ring] + " cm";
      const label = s.turn
        ? `turn ${turns[ring]}° ${s.turn > 0 ? "right" : "left"}`
        : s.back
        ? `${distanceText} back`
        : `${distanceText} ${s.bearing === 0 ? "ahead" : `${Math.abs(s.bearing) > 25 ? "more" : "a bit"} ${s.bearing > 0 ? "right" : "left"}`}`;
      p.dataset.label = label;
      p.jogMove = move;
      svg.appendChild(p);
      wedges.push(p);
    }
  }
  for (let ring = 0; ring < 4; ring++) {
    const mid = (ringEdges[ring] + ringEdges[ring + 1]) / 2;
    addText(...pt(mid, 0), distanceLabels[ring]);
    addText(...pt(mid, 180), distanceLabels[ring]);
    addText(...pt(mid, 90), `${turns[ring]}°`);
    addText(...pt(mid, -90), `${turns[ring]}°`);
  }
  const nose = document.createElementNS(svgNS, "path");
  nose.setAttribute("d", `M${c},${c - ringEdges[0] + 4} L${c - 7},${c + 6} L${c + 7},${c + 6} Z`);
  nose.style.fill = "var(--bs-primary)";
  nose.style.pointerEvents = "none";
  svg.appendChild(nose);

  let active = null;  // {wedge, id, timer}
  let counter = 0;
  const FILL = { running: "var(--bs-primary)", done: "var(--bs-success)", aborted: "var(--bs-danger)", stopped: "var(--bs-warning)" };

  function show(wedge, result) {
    const state = result.state;
    if (wedge) wedge.style.fill = FILL[state] || "var(--bs-tertiary-bg)";
    const label = wedge ? wedge.dataset.label : "";
    statusEl.className = `small mt-1 ${state === "aborted" ? "text-danger" : ""}`;
    statusEl.textContent =
      state === "running" ? `Moving: ${label}` :
      state === "done" ? `Done: ${label}` :
      state === "stopped" ? `Stopped: ${label}` :
      state === "aborted" ? `Couldn't: ${result.reason || "unknown reason"}` : "";
  }

  function post(url, body) {
    return fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) })
      .then((r) => r.json());
  }

  function sendHold() {
    if (!active) return;
    const mine = active;
    post(moveUrl, { move_id: mine.id, move: mine.wedge.jogMove })
      .then((result) => { if (active === mine && result.move_id === mine.id) show(mine.wedge, result); })
      .catch(() => { if (active === mine) { statusEl.className = "small mt-1 text-danger"; statusEl.textContent = "No connection to the robot"; } });
  }

  svg.addEventListener("pointerdown", (evt) => {
    const wedge = evt.target.jogMove ? evt.target : null;
    if (!wedge) return;
    evt.preventDefault();
    svg.setPointerCapture(evt.pointerId);
    for (const w of wedges) w.style.fill = "var(--bs-tertiary-bg)";
    active = { wedge, id: `${Date.now()}-${++counter}`, timer: null };
    wedge.style.fill = FILL.running;
    sendHold();
    active.timer = setInterval(sendHold, repeatMs);
  });

  function letGo() {
    if (!active) return;
    const mine = active;
    clearInterval(mine.timer);
    active = null;
    post(releaseUrl, {})
      .then((result) => { if (!active && result.move_id === mine.id) show(mine.wedge, result); })
      .catch(() => {});
  }
  svg.addEventListener("pointerup", letGo);
  svg.addEventListener("pointercancel", letGo);
  window.addEventListener("blur", letGo);
}
