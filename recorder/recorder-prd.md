# PRD: recorder

Status: brief, 2026-12-02. Stage 1 (recording) built 2026-12-05; the
curator, album and expiry are stage 2, once there are real recordings
to tune the scoring on.

### Built (stage 1)

- Trigger, linger, manual switch, disk guard with hysteresis
  (`min_free_gb` / `resume_free_gb`), R badge (URL injected once in
  `shared/web.py`'s `use_shared_templates`, so every app gets it on
  its next restart).
- Frames at `frame_hz`, scaled from the camera's 1280x960 to 640x480,
  named `<gps_s>.jpg` (ms). Nav interpolated to each frame's exposure
  time with `shared/nav_buffer.py` (promoted from the bore-sight
  capture). A frame whose nav can't be interpolated is kept with
  `nav: null` and counted.
- `drive.jsonl` minus the PID tuning constants and firmware strings;
  `events.jsonl` from navigate's feed plus a 1 Hz poll of jobs' and
  missions' `/control/status` while recording.
- NCOM copied `ncom_copy_delay_s` after the end, trimmed to the span
  by decoding packet GPS times, in a nice-19 thread. Recordings that
  missed it (a restart) are picked up by the same sweep.
- A recording left open by a crash is closed on the next start
  (`stopped_by: interrupted`).
- Page: status, manual switch, recordings grouped by day (newest day
  open), each with what ran (mission, jobs, paths) and any problems
  (aborts, GNSS holds, an unusual end), pinned / backed-up marks. The
  summary is worked out from `events.jsonl` in the background sweep and
  kept in `meta.json`.
- First real use, 2026-12-05 (two "Water stable beds" missions): 34
  recordings, 4,959 frames, none without nav or dropped, ~580 MB per
  hour recorded, recorder ~12% of a core.
- Each path is its own recording, not each job as planned above: the
  water and fill steps outlast the linger. Left as is (Ben, 2026-12-05):
  there's no point recording a parked robot. Revisit if the many pieces
  get in the way; moves that don't go through navigate (the drive page)
  aren't recorded either, so a motion-based trigger may be the answer.

## Why

Everything next depends on recorded data: the experience map (where
the robot can drive), the known-pose 3D map, exploration, plant
mapping. The xNAV makes every frame worth more than usual: each one comes
with a centimetre-level, well-aligned pose, i.e. ground truth. That
asset won't last for ever, so recording should start now and run
during the driving that's happening anyway.

None of the existing logs will do. They're all deleted after 2 days
(`log_retention_days: 2` across oxts-nav, drive, navigate, jobs,
missions, waterbutt, wheelspeed), so a recording must keep its own
copy of everything it needs.

Everything runs on the Pi 4, including processing (it's idle most of
the time). That keeps it one machine for anyone else running GR6, and
one machine for development.

## Two tiers

1. **Recordings**: one folder per drive, everything at full rate. For
   anything that needs continuous sequences.
2. **The album**: the best few frames per map square and heading
   direction, kept indefinitely. Its size is set by the garden's area,
   not by how long the robot has driven: driving the same route 100
   times costs no more than driving it once. Roughly 1 m squares x 8
   headings, at most 20 frames per square, ~50 KB each: ~1 MB per m^2.

A **curator** fills the album from the recordings when the Pi is idle.
After that the recordings can expire.

## When it records

- Whenever navigate is running a path or a turn, whatever started it
  (job, mission, boresight run, the navigate page). Detected from
  navigate's feed, so nothing else has to tell the recorder anything.
- A manual on/off switch on the recorder page, for anything else.
- A recording starts with the first, and ends a set time (say 10 s)
  after the last. So a job's steps, and the pauses between them, land
  in one recording rather than dozens.
- Status bar: an "R" badge after the "W". Green while recording, grey
  when not, red when the disk guard has stopped it. Same pattern as the
  W badge in `shared/web/static/sysstatus.js`.

## What a recording holds

`recorder/data/recordings/<YYMMDD_HHMMSS>/`:

- `frames/<gps-time>.jpg`: camera frames, read the way aruco reads
  them (`shared/frame_ipc.py`). Up to 2-3 per second at 640x480; the
  rate is a config value.
- `frames.jsonl`: one row per frame. GPS time AND Pi monotonic time,
  the xNAV nav and status interpolated to the frame time (position,
  attitude, velocities, angular rates, accuracies, GNSS mode), the
  camera calibration id, and hpr_cb/d_xc_b at the time.
- `ncom/`: the raw 100 Hz NCOM for the recording's time span, copied
  from oxts-nav's raw logs when the recording ends (oxts-nav's own
  copies expire in 2 days).
- `drive.jsonl`: drive's feed (wheel velocities, motor outputs, stall
  flags) at its own rate.
- `events.jsonl`: what was running (job, mission, path, step), stalls,
  aborts. From navigate's and jobs' feeds and status.
- `meta.json`: start, end, size, pinned, curated.

Every record carries both GPS time and Pi time. The boresight capture
carried only Pi time, and the offset had to be recovered by hand.

## Keeping, curating, purging

- **Expiry: the 14 most recent drive days.** Recordings are kept if
  their date is among the 14 most recent dates that have any
  recordings. Days without driving (a holiday) don't count.
- **Never deleted before it's curated**, whatever its age.
- **Pin** keeps a recording for good: an interesting drive, a fault,
  a boresight run.
- **The curator** scores each frame for its square and heading bin:
  - distance from the square's centre;
  - distance from the heading bin's centre;
  - facing into the sun: the sun's direction is computed from GPS
    time and position, so no image analysis is needed;
  - exposure: mean brightness and clipped fraction, which catches dusk
    and glare;
  - sharpness: variance of the Laplacian, which catches motion blur;
  - recency: newer beats older at similar quality, or the album
    freezes on its first summer. One per season is a later
    refinement.
  
  It keeps the best N per (square, heading) in
  `recorder/data/album/`, each frame with its full row from
  `frames.jsonl`.
- Purging is suggested at first (the page lists what would go and
  why) and becomes automatic once trusted.

## Disk guard

- Recording stops, and the R badge goes red, when free space on `/`
  drops below a threshold (config, say 3 GB).
- The guard never deletes anything itself.
- Budget at 2 frames/s: ~400 MB per hour of driving. The card has
  ~10 GB free (2026-12-02).

## Backup and restore

`/home/pi/share` is already a network share (`amundsenShare`), so:

- **Backup** is copying folders to the desktop through the share,
  started by Ben. No new mechanism.
- **Restore** is copying them back.

The recorder's page makes this easy: it lists recordings and the album
with dates, sizes, pinned/curated, and which have been marked backed
up. A "mark backed up" button, so expiry can prefer those.

## Never on GitHub

`recorder/data/` holds pictures of the house and garden: git-ignored
like every other `data/` folder.

## Shape

The usual app: Flask, the shared header and template, config-driven,
systemd unit, port 8014. It's a one-way consumer of the oxts-nav,
drive and navigate feeds and the camera frames. It never sends
commands.

map-manager is separate. It keeps the fixed map origin and the grid
code, and later holds the maps derived from recordings (coverage, the
experience map, the 3D map). The recorder's squares use that same
origin, so the album and the maps line up.

## Open

- Grid square size (1 m?) and heading bins (8?).
- N per square: 20 in total, or a few per heading bin.
- Frame rate and resolution trade-off against the 3D map's needs.
  Settle by trying it.
- Whether the camera service can supply recorder and aruco together
  without dropping aruco's rate.
- When the curator runs: after each recording, or once a day when idle.
