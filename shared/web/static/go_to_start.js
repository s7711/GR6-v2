// "Go to start" button, shared by the navigate, jobs and missions pages:
// the robot turns to face the start of the chosen path (or job's/mission's
// first path), drives straight to it and turns onto its first heading - a
// one-off job run by the jobs service (jobs/go_to_start.py). `url` is the
// page's own endpoint (navigate and missions proxy to jobs, to avoid CORS).
// Over 1 m away (or if it would discard a job's resume point) the server
// says needs_confirm and this asks first; over 3 m it's refused.
function goToStart(url, body, messageEl) {
  const say = (text, kind) => {
    if (!messageEl) return;
    messageEl.textContent = text;
    messageEl.className = `small mt-2 ${kind === "error" ? "text-danger" : "text-body-secondary"}`;
  };
  const post = (b) => fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(b) })
    .then((r) => { if (!r.ok) throw new Error(`${r.status} ${r.statusText} from ${url}`); return r.json(); });
  const done = (r) => {
    if (r.ok === false && r.needs_confirm) {
      if (confirm(`${r.reason}.\n\nThe robot will turn and drive straight there. Make sure the way is clear.\n\nGo?`)) {
        return post({ ...body, confirmed: true }).then(done);
      }
      say("Go to start cancelled.");
      return;
    }
    if (r.ok === false) { say(r.reason || "Couldn't go to the start.", "error"); return; }
    say(r.ran ? `Going to the start of ${r.target_path}: ${r.distance_m} m at ${r.bearing_deg}°.`
              : `${r.reason || "Already at the start"}.`);
  };
  say("Planning…");
  return post(body).then(done).catch((e) => say(e.message, "error"));
}
