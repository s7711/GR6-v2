# PRD: planner

Status: 2026-12-27 first build on hassel (uncommitted): plant store and pages, HTTPS, safe routes (build + plan + map layers). 2026-12-28: gr6-ai /api/find (tested at the desk), pixel -> ground and park pose (target.py), jobs `photo` step, trip step builders (trips.py, dry-run on the Green bucket). Not yet: the trip runner (planner driving the jobs one by one), Start, robot tests.

## What it is

The service that turns "water this plant" into robot trips.
Someone takes a photo of a plant on their phone and says how often and how
much. The planner finds a way there over routes the robot already knows,
finds the plant with the camera, waters it, and reports back with a photo.

Ben's test for it (2026-12-27): his wife should be able to use it. She has
no interest in programming and no patience for robots that are annoying.
So the measure is "she gives one instruction and it just happens", not
centimetres.

Winter version: nothing needs watering, so the first target is a bucket
for the robot to fill. That's a better test anyway, because what's in the
bucket shows how much water landed.

## Where it fits

`drive` → `navigate` → `jobs` → `missions` → **planner**, alongside
`waterbutt` (refills) and `gr6-ai` (Claude).

- The planner never drives the motors and never runs navigate's control
  loop. It saves navigate paths (`POST /api/paths/<name>`), builds a job
  and a mission from them, and starts the mission the way the Missions
  page does. So Stop, Resume, logging, the obstacle stop, the stall cutoff,
  the lost and GNSS holds and GR6-AI's abort handling all apply unchanged.
- Refills go through `waterbutt` (`fill` steps), with its QC marker check
  and level estimate as now.
- Finding the target goes through `gr6-ai`, which holds the Claude key
  (`/etc/gr6-ai.env`, read only by gr6-ai) and the daily spend limit.

Port 8019. Icon: a watering can.

## Pages

### Plants (the main page)

A grid of thumbnails, one per plant (or bucket). Each shows:
- the photo and the name;
- an on/off switch;
- last watered and the last outcome in plain words ("watered 09:12",
  "couldn't reach: blocked by the gate").

Tapping a thumbnail opens a settings dialog:
- how much: **0.5 or 1 litre**, not a free amount (see "Water and the
  tank");
- name;
- the visit history with the robot's own photos;
- delete, with a confirm.

One **Start** button: water every plant that's switched on, now. No
timetable yet (see "Out of scope").

The page header shows the robot's battery, so a flat battery is obvious
before a round fails.

### Add a plant

Opens the phone camera. The framing guide is a circle in the middle for
the plant, with the advice "stand about 2 m back so the photo shows
plenty of what's around it". The background is what lets the robot
recognise the place, and later lets us localise the photo against the
vision map.

When the photo is taken the page records:
- the phone's position and its accuracy (browser location);
- the compass heading the camera was pointing (`deviceorientationabsolute`
  on Android Chrome);
- the time.

The target's estimated position = phone position + about 2 m along the
heading, with an uncertainty of the phone's accuracy plus a metre. The page
shows that estimate on a small map (see "Maps") so a wildly wrong fix is
obvious. It can't be dragged: drawing on a map isn't what Ben's wife wants.

Defaults filled in: 1 litre, on. One button: "Water this".

### Safe routes

The routes the robot knows it can drive, on a map:
- built from tracks it has driven successfully (recorder runs, and
  navigate paths that completed);
- each route can be switched off (for example, something now parked
  across it);
- a route planned for a trip is drawn here as well, so you can see what
  the robot means to do.

A trip that reaches its target adds its final approach as a new route, so
the known area grows with use. That's "explore" in its simplest form,
without grass segmentation.

### Certificate help

Download button for the planner's own certificate authority, and the
Android steps (Settings → Security → Encryption & credentials → Install a
certificate → CA certificate), and the certificate's expiry date.

## HTTPS

Phone browsers only give location and compass to secure pages. So the
planner, alone among the services, serves HTTPS.

- `mkcert` on hassel makes a local certificate authority and a
  certificate for `hassel.local` plus hassel's LAN address. The CA's
  private key stays on hassel (mkcert's own folder). It's never copied off
  hassel and never committed.
- Each phone installs the CA once (the help page).
- An HTTPS page isn't allowed to call our plain-HTTP services, so the
  planner's server makes every call to the other services; the page talks
  only to the planner.
- mkcert certificates last about two years; the help page shows the
  expiry date, and the Plants page warns 30 days before.

## A trip

0. **Fill.** Every trip starts at the waterbutt: the tank holds 1 litre
   (60 s of pumping), so on this robot every 1 litre plant is its own
   tankful, and two 0.5 litre plants share one. The existing waterbutt
   paths do this: "safe return" (ending with the turn that brings the
   aruco QC marker into view), the `fill` step with its QC check, then
   "safe leave". They haven't been run for a while, so they're re-tested
   first (test stage 1).
1. **Route.** Plan from the end of "safe leave" to the safe-route point
   nearest the target, over the safe-route graph (shortest path). Saved
   as a navigate path, ending facing the target.
2. **Last leg.** From the end of the route towards the target's estimated
   position, slowly, obstacle stop on, stopping 1.5 m short, or sooner if
   the target is seen.
3. **Find the target.** gr6-ai is given the reference photo and the live
   frame and asked: is the target in view, and where is its base in the
   image? If not in view, turn in steps and look again, within a limit.
   Code, not Claude, turns the pixel into a ground position: camera
   calibration + boresight + INS pose + flat ground (as obstacle-geometry
   already does).
4. **Park alongside.** The water lands about 1.2 m to the robot's right
   (see "Spout"), so the robot doesn't drive up to the target: it drives a
   short path that ends parked beside it, target on its right, with the
   landing spot on the target's ground position. The camera can't see the
   target for that last bit, so it's on the INS alone, which is very
   accurate over a couple of metres.
5. **Water** for the set time (a jobs `water` step), plus the drain time
   if this is the last plant on this tankful (see below).
6. **Turn and look.** Turn right about 90° in place (a jobs
   `turn_to_heading` step) to face the target, about 1.2 m away, and take
   the "after" photo. It goes in the plant's history with the outcome and
   the time.
7. **Back to the waterbutt** for the next plant, or home at the end.

When anything fails the robot stops, says why in plain words, and doesn't
retry that plant until the next Start. A failed visit keeps the last frame
before the failure instead (gr6-ai already keeps frames before a stop).

**How it runs (2026-12-28).** Not one job: jobs has no conditional steps,
and a trip has to look and decide in the middle. So the planner runs a
trip as a short series of jobs through the jobs service, deciding between
them - the same way gr6-ai makes its moves (save a path in navigate, save
a job, start it, wait; `gr6-ai/robot_io.py`). It never drives the motors.
The pieces (`trips.py`):

- **out**: turn to 210°, "Safe waterbutt leave", 5 s pause, the planned
  route, turn to face the target's estimate.
- **look** (planner): camera frame + INS record -> gr6-ai `/api/find` ->
  `target.ground_point`. Not seen: turn in steps and look again. Seen but
  the range isn't sure enough (`MAX_FIX_SIGMA_M`, 0.3 m): drive closer
  along the bearing and look again. Bearing is good at any range; range
  isn't, because the camera is only ~13.5 cm up (at 2.5 m, 0.1° of pitch
  or ~1 pixel is ~5 cm, growing with range squared).
- **park**: straight to the park point (`target.park_pose`) at 0.15 m/s,
  obstacle stop on. The park point is ~1.2 m short of the target and
  0.31 m left of the approach line, so the target is still in view from
  there, ~1.2 m ahead, where a fix is good to ~7 cm: look once more and
  check the park point still holds before turning.
- **water**: turn left 90° to the park heading (3° tolerance: 6 cm at
  the landing spot), water, turn right 90° to face the target, `photo`.
- **home**: route to the start of "Safe waterbutt return", 10 s
  "Safe waterbutt return" (GNSS left on), then the existing
  "Fill with water" job (QC turn to 165°, fill).

One new jobs step type, small and general: `photo` (label) saves the
current camera frame as `jobs/data/photos/<stamp>_<label>.jpg` (served at
`/photos/<file>`, kept as long as job logs) and moves straight on. A photo
that can't be taken is logged `skipped_no_photo`, never a failed job. The
planner copies it into the plant's history.

Dry run 2026-12-28, Green bucket: out 7.3 m (the route first heads away
from the bucket - "Safe waterbutt leave" ends in an odd place for the
stables side; Ben: it works, leave it), last leg 1.8 m off the driven
ground; home 7.8 m to the start of "Safe waterbutt return".

**Obstacle stop (2026-12-28 robot test).** The planner turns navigate's
obstacle stop ON for every leg off the driven routes (last leg, park,
re-park) and leaves it at navigate's default (off) on the safe routes,
which the robot has driven many times. On the route from the waterbutt
to the stables side it fired three times at the same spot on open gravel
(nothing within 0.5 m in the camera) - something there reads as raised to
obstacle-geometry; not yet looked into. It is OFF while docked (the
return path, the fill job and the leave path start against the stand,
which the stop and the turn check would refuse). For Ben to review.

## Spout

Measured by Ben 2026-12-27, from the xNAV: the spout is 308 mm behind,
205 mm right and 300 mm up, and points right (90° clockwise from
forward). The jet rises about 0.9 m and lands about 1 m further right.
So the landing spot is about 0.31 m behind and 1.2 m right of the xNAV,
on the ground. These are first estimates, in config; the bucket tests
will refine the landing spot.

## A round (the Start button)

The planner takes every plant that's switched on, orders the visits
(nearest next, starting from where the robot is), and packs them into
tankfuls. The planner then runs the round itself, one trip at a time (see
"How it runs" above): not one jobs mission, because a trip has to look and
decide in the middle. A plant whose visit fails is skipped until the next
Start (Ben, 2027-01-01: GR6-AI may decide to retry once it can read the
event log, with roughly 4-10 tries at most).

## Water and the tank

The tank has to be completely empty before it's filled; there's no level
sensor, and waterbutt's level estimate (pump-on time since the last fill)
refuses a fill until it believes the tank is empty. So:

- Amounts are 0.5 or 1 litre, so plants pack exactly into tankfuls. The
  tank holds 1 litre, so that's a return to the waterbutt for every litre.
- The **last plant on each tankful gets an extra 20 s** of pumping (config)
  to make sure the tank is empty. It gets over-watered a little; that's
  accepted.
- Nothing is pumped anywhere else. (The old trick of emptying the tank on
  the way home is dropped: we don't want to water people.)
- Between tankfuls the round goes back to the waterbutt for a fill.
- At Start, if the level estimate doesn't say empty, the round first
  empties the tank on the first plant, so a half-used tank from an aborted
  round doesn't leave the planner guessing.

## Claude's part

A new brief alongside gr6-ai's `ROBOT.md`: "find the thing in this
reference photo". It isn't plant-specific, so a bucket works the same way.
It answers in view or not, the pixel of the base, and how sure it is. It's
tested first on photos at a desk, then from the robot's camera. Spend is
counted in gr6-ai's ledger, under the same daily limit.

Built 2026-12-28: `gr6-ai/FIND.md` (the brief) and `gr6-ai/finder.py`,
one call with structured output (in_view, base pixel, box, confidence,
note), behind `POST /api/find` (multipart: reference, frame - the live
camera if left out - and name). Every call is kept in
`gr6-ai/data/finds/`. Model `find_model` (default gr6-ai's model, Haiku
5.5). Desk tests with Ben's daylight photo as the reference, about
$0.0004 a call:

- last night's photo of the bucket, cropped to 640x480: found, base pixel
  on the bottom edge of the bucket, confidence 0.75, watering cans ignored;
- two robot frames of the same corner without the bucket (261218,
  261210): not in view, rightly - it named the green watering cans and a
  white bucket in the arch as not the target.

Still to test: the robot's own view of the bucket.

## Maps

Our own maps, not OpenStreetMap. OSM shows nothing useful inside a garden,
needs the internet, and fetching tiles would tell a tile server where the
garden is. The viewer's Map page already draws everything we have in local
metres: the vision maps, boundaries, paths, WiFi, obstacles.

- The planner publishes its own map layers (`planner/data/layers/`):
  plants with their position uncertainty, the safe routes, and the
  planned route of the current trip. So they appear on the viewer's Map
  page with no extra work.
- The planner's own pages (the add-plant check, Safe routes) draw the
  same way with the viewer's map code, cut down to the layers that page
  needs.

## Data (private, git-ignored)

`planner/data/`:
- `plants/<id>/plant.yaml`: name, settings, on/off, estimated position and
  its uncertainty, phone heading, created;
- `plants/<id>/photo.jpg` (the reference) and `visits/` (the robot's
  photos);
- `plants/<id>/history.jsonl`: one line per visit;
- `routes/`: the safe-route graph and where each route came from.

Positions are lat/lon, like navigate's paths. None of it goes to GitHub.

## Config

`planner:` host, port 8019, icon; pump seconds per litre (60); tank
capacity; drain time (20 s); back-off distance for the after photo; spout
exit point, landing spot and arc height (robot frame); approach stop
distance; Claude look limits.

## Test stages

0. Desk: HTTPS and the certificate on Ben's phone, then his wife's; add a
   plant; Claude finds a bucket in photos.
1. Re-test the waterbutt paths ("safe return", the QC marker turn, `fill`,
   "safe leave"), tap off and no tank first.
2. A bucket in a mapped area (pool or stables), with tank, pump and
   waterbutt fitted. Ben measures what's in the bucket.
3. A bucket just outside a mapped area.
4. Further out, as the safe routes grow.

## Out of scope for now

- Charging. That needs a new robot; for now Ben puts the robot out.
- Checking the water hit (a wet patch). Ben checks, or measures the bucket.
- Pot heights and the water's arc. Ground spot only.
- Grass segmentation and a real explore function. Spring, when the long
  areas are drivable.
- A timetable (every day, every 2 days, a time of day). Ben presses
  Start for now.
- Skipping a round when it has rained.
- Push notifications. The Plants page is where she looks.

## Open questions

- Tank capacity, and the spout measurements (Ben).
- Whether the robot's own "after" photo should replace or join her
  reference photo, as the plant grows and the seasons change.
- With the landing spot 1.2 m to the right, the robot needs room beside
  the target to park. Where there isn't room (against a wall), the target
  can't be watered from that side; the route planner has to pick a side.
