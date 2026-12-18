// Header status badges (battery, wifi, CPU, GPS position mode, Aruco
// marker status) — every service's shared header watches the
// manager's /ws/system, oxts-nav's /ws/nav, aruco's /ws/aruco, and
// drive's /ws/drive directly, cross-port, via connectWsUrl (same
// pattern as aruco's own Map page reading oxts-nav's /ws/nav). See
// shared/sysstats.py for what the manager is reading. Each of these is
// a separate, independently-retrying websocket (see ws-utils.js) — if
// the owning service isn't running, its badge just stays at its
// initial "—" default (set in base.html) rather than anything more
// elaborate.

(function () {
  const wsUrl = MANAGER_URL.replace(/^http/, "ws") + "ws/system";

  // Battery voltage badge (added 2026-09-01, replacing the CPU
  // temperature badge - the new electronics has a big fan and the CPU
  // runs comfortably cool, but the battery is worth watching). Red
  // below drive's own configured battery_low_voltage_v, green at/above
  // - sent alongside the reading itself in drive's feed so this page
  // doesn't need its own copy of drive's config. Two states only (no
  // amber) - deliberately simple until there's a reason for more.
  // Unfiltered raw reading for now - drive-prd.md notes filtering (a
  // slow ~60s average) as a possible future addition, once it's known
  // how noisy the real sensor is.
  if (DRIVE_WS_URL) {
    connectWsUrl(DRIVE_WS_URL, (msg) => {
      const battery = document.getElementById("sys-battery");
      if (msg.battery_voltage_v === undefined || msg.battery_voltage_v === null) {
        battery.textContent = "—V";
        battery.className = "badge text-bg-secondary";
        return;
      }
      battery.textContent = `${msg.battery_voltage_v.toFixed(1)}V`;
      const lowThreshold = msg.battery_low_voltage_v;
      battery.className = "badge " + (
        lowThreshold !== undefined && lowThreshold !== null && msg.battery_voltage_v < lowThreshold
          ? "text-bg-danger" : "text-bg-success"
      );
    });
  }

  connectWsUrl(wsUrl, (msg) => {
    // Thresholds for wifi quality (%): this Pi's signal is never seen
    // above ~4/5 bars in practice (never 5/5) — so rather than a scale
    // that requires 5/5 for "good", the old bar 3/5's own quality range
    // (35-49 out of 70, i.e. 50-70%) is used as the transition: its
    // midpoint (60%) is green, its low end (50%) is amber, anything
    // below (bar 2 and under) is red. See Ben's spec in the header
    // status badges discussion (2026-07-24).
    const WIFI_GREEN_PERCENT = 60;
    const WIFI_AMBER_PERCENT = 50;

    const wifi = document.getElementById("sys-wifi");
    // "+" whenever a wifi device is set to Scanner mode (network's own
    // signal-strength logging — see network/scanner_state.py) - a plain
    // visible reminder so it's never silently left on, per Ben's own
    // worry 2026-09-08 about "forgetting" a device is dedicated to
    // scanning instead of its normal job.
    // "(K)": first letter of the access point's name from config.yaml's
    // network.bssid_names, "?" if its BSSID isn't listed (Ben,
    // 2026-12-10, to see roaming); full name in the tooltip.
    const ap = msg.wifi_ap;
    wifi.textContent = (msg.wifi_scanning ? "Wifi+" : "Wifi") + (ap ? `(${ap.letter})` : "");
    wifi.title = ap ? `Wifi signal - ${ap.name}` : "Wifi signal";
    if (msg.wifi_percent === null) {
      wifi.className = "badge text-bg-secondary";
    } else {
      wifi.className = "badge " + (
        msg.wifi_percent >= WIFI_GREEN_PERCENT ? "text-bg-success"
        : msg.wifi_percent >= WIFI_AMBER_PERCENT ? "text-bg-warning"
        : "text-bg-danger"
      );
    }

    const cpu = document.getElementById("sys-cpu");
    if (msg.cpu_percent === null) {
      cpu.textContent = "CPU —";
      cpu.className = "badge text-bg-secondary";
    } else {
      cpu.textContent = `CPU ${Math.round(msg.cpu_percent)}%`;
      cpu.className = "badge " + (
        msg.cpu_percent >= 90 ? "text-bg-danger"
        : msg.cpu_percent >= 70 ? "text-bg-warning"
        : "text-bg-success"
      );
    }
  });

  // GPS position mode ("G"): green for an RTK integer fix (any of the
  // "*integer" variants — RTK/gx/ix), red for any SPS-only fix (no
  // corrections applied), grey for None (no fix at all), dark for GAD
  // (OxTS's confusingly-named "GenAid" mode — see the 2026-07-23 UCOM
  // session notes), amber/orange for anything else (float, differential,
  // WAAS, etc — a real fix, just not RTK-quality).
  if (OXTSNAV_WS_URL) {
    connectWsUrl(OXTSNAV_WS_URL, (msg) => {
      const gnss = document.getElementById("sys-gnss");
      gnss.textContent = "G";
      const code = (msg.status || {}).GnssPosMode;
      const name = (code !== null && code !== undefined) ? NCOM_GPS_MODE_STRINGS[code] : undefined;
      gnss.className = "badge " + (
        name === undefined ? "text-bg-secondary"
        : name === "None" ? "text-bg-secondary"
        : name === "GAD" ? "text-bg-dark"
        : /integer/i.test(name) ? "text-bg-success"
        : /SPS/i.test(name) ? "text-bg-danger"
        : "text-bg-warning"
      );
    });
  }

  // Aruco marker status ("A"): red (an unmapped marker is visible —
  // takes priority, since it means something needs surveying) beats
  // green (a mapped marker is visible and being used for GAD aiding),
  // beats grey (nothing visible). No amber yet — see Ben's spec.
  if (ARUCO_WS_URL) {
    connectWsUrl(ARUCO_WS_URL, (msg) => {
      const aruco = document.getElementById("sys-aruco");
      aruco.textContent = "A";
      const hasUnmapped = Object.keys(msg.unmapped || {}).length > 0;
      const hasVisible = (msg.visible_ids || []).length > 0;
      aruco.className = "badge " + (
        hasUnmapped ? "text-bg-danger"
        : hasVisible ? "text-bg-success"
        : "text-bg-secondary"
      );
    });
  }

  // Wheelspeed GAD switch ("W"): green if the switch is on, grey if
  // off - deliberately just "whatever the switch says", not a third
  // "on but not actually sending" state (e.g. no GPS time yet) - see
  // Ben's spec 2026-09-08: wheelspeed isn't a priority when there's no
  // valid time, so that gap isn't worth a badge colour of its own.
  if (WHEELSPEED_WS_URL) {
    connectWsUrl(WHEELSPEED_WS_URL, (msg) => {
      const wheelspeed = document.getElementById("sys-wheelspeed");
      wheelspeed.textContent = "W";
      wheelspeed.className = "badge " + (msg.gad_enabled ? "text-bg-success" : "text-bg-secondary");
    });
  }

  // Recorder ("R"): green while recording, grey when not, red when the
  // disk guard has stopped it - see recorder/recorder-prd.md.
  if (typeof RECORDER_WS_URL !== "undefined" && RECORDER_WS_URL) {
    connectWsUrl(RECORDER_WS_URL, (msg) => {
      const recorder = document.getElementById("sys-recorder");
      recorder.textContent = "R";
      recorder.title = msg.guard_tripped ? "Recorder stopped: disk nearly full"
        : msg.recording ? `Recording ${msg.current || ""}` : "Recorder idle";
      recorder.className = "badge " + (
        msg.guard_tripped ? "text-bg-danger"
        : msg.recording ? "text-bg-success"
        : "text-bg-secondary"
      );
    });
  }

  // Vision ("V", 2026-12-18): green while vision GAD has sent a fix in
  // the last VISION_FRESH_S, amber while live vision is running (or
  // sending) but hasn't, grey when live vision is off. Tooltip: map,
  // last fix's inliers and sd, or why it wasn't sent.
  const VISION_FRESH_S = 2.0;
  if (typeof VISION_WS_URL !== "undefined" && VISION_WS_URL) {
    connectWsUrl(VISION_WS_URL, (msg) => {
      const vision = document.getElementById("sys-vision");
      if (!vision) return;
      vision.textContent = "V";
      const last = msg.last || {};
      const fresh = msg.sending && msg.sent_age_s !== null && msg.sent_age_s !== undefined && msg.sent_age_s <= VISION_FRESH_S;
      vision.className = "badge " + (fresh ? "text-bg-success" : msg.running ? "text-bg-warning" : "text-bg-secondary");
      vision.title = !msg.running ? "Vision off"
        : `Vision ${msg.sending ? "sending" : "running, not sending"} (${msg.map})`
          + (last.sent ? ` - ${last.inliers} inliers, sd ${Math.round(100 * last.sd)} cm`
             : last.reason ? ` - last frame: ${last.reason}` : "");
    });
  }
})();
