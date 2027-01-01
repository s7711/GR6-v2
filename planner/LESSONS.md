# Planner lessons: what went wrong on real trips, and what to do about it

A running list from the robot trials, written so that whoever runs a trip
(Claude now, GR6-AI/Haiku later) can recognise a failure from its message and
know the fix. Newest first within each section. Where a fix is now in the
code, it says where. "Do" lines are instructions for the trip runner.

## Finding where the plant is

**Far ground points are wrong on sloping ground (12-29).**
Symptom: the first look puts the plant 3-4x too far away (5.4 m, 6.7 m when it
was ~1.7 m); the drive to the park point heads past the plant or hits it.
Cause: the camera is 13.5 cm above the ground. At 1.5-2 m the plant's base is
only ~5 deg below the horizon, so a few degrees of slope between the robot and
the plant (robot pitched -5.0 deg at the route end, -2.3 deg beside the pots)
multiplies the range. Close looks (under ~1 m) are fine.
Fixed: target.PITCH_SIGMA_DEG 0.2 -> 2.0, so far fixes carry honest sigmas;
robot_client.fuse_range pulls a loose first fix's range towards the stored
position; robot_client.survey sights the plant from more than one side.
Do: trust Haiku's left-right position (bearing) far more than its distance.
Never drive on a single far range.

**Sight the plant from two or more sides (12-29, Ben).**
Bearings from different directions cross at the plant, with no ground plane
involved. Haiku looks are cheap (~$0.0005), so take more of them whenever the
position is uncertain.
Fixed: robot_client.survey - viewpoints 35 deg either side of the first look,
same distance (2-4 m), then target.triangulate (rays + ranges + stored
position, inverse-variance). Close looks add rays too; stop at sigma <= 6 cm.
Do: if the fix sigma is still > ~0.1 m before watering, look from another
side.

**A precise fix can be the wrong plant (12-29).**
Pool daisy 1 was watered as Pool daisy 3: the survey triangulated very
tightly (sigma 3 cm) onto the look-alike daisy, 3.3 m from daisy 3's stored
position. The after photo showed it. Today's correct fixes were 0.13-0.81 m
from the stored positions.
Fixed: robot_client.lookalike - a fix more than 1.5 m from the stored position
stops the visit before watering.
Fixed (2027-01-01): robot_client.after_check - Haiku compares the after
photo with the reference; a clear "not the same" marks the visit wrong
plant and its fix is not used (History page: "Not wrong" undoes it).
Do: always compare the after photo with the reference photo. Approach from a
side where the look-alike is out of view (daisy 3: from the north, the small
pot's side, rather than from the orange bucket, which puts daisy 1 in view).

**Small targets need a tight fix (12-29).**
The small pool pot (~15 cm) was "watered" from where the after photo showed it
~2 m away, not 1.2 m: the jet would have fallen short. Its fix had sigma 0.32 m
from only two looks.
Do: for small pots, require a triangulated sigma well under the pot radius
before pumping.

**Fixes repeat to 0.2-0.3 m, whatever sigma they claim (12-29 afternoon).**
Second visits to six plants landed 0.03-0.32 m from the morning fixes, while
each fix claimed 2-8 cm. Not the xNAV: every dock passed QC both sessions with
the same offsets. It is which point Haiku calls the base, the ground model and
the ray geometry - correlated errors, like vision's.
Do: treat a fix as +/-0.25 m; the after photo is the real check.

**Close looks at a big bush are dropped (12-29 afternoon).**
Beside a big bush the box touches the frame edge, so the close looks are not
used ("look_not_used: cut off by the frame edge" in the log, logged since
14:20). The fix then rests on the survey alone. Pool daisy 3 (62 deg spread):
fine. Pool daisy 2 (two far looks 12 deg apart, box over the whole border):
aimed at the dead plant beside it - marked wrong plant on the History page.
Do: for big bushes, trust only a survey with a wide spread; if the close looks
all drop and the spread is narrow, survey again rather than water.

**Look-alike pots: check the order in the row (12-28/29).**
Haiku is unsure which of the three heather pots is which (confidence 0.35-0.6)
but gets it right when it uses the neighbours (the black-saucer pot, the hose
reel). Pot 3 is the southern one, by the hose reel, on a black saucer.
Fixed (2027-01-01): plants have notes ("How to tell it apart", Plants page),
sent with every find; FIND.md tells Haiku to decide look-alikes by their
neighbours and name the one it used.
Do: describe neighbours in the plant notes; check Haiku's note names them.

## Getting there

**Approach along a border ends on the next plant (12-29, Ben).**
Symptom: "couldn't get a clean view of the target" - the plant fills the frame
and its base is cut off; turns refused beside it.
Cause: the route came in along the daisy border and stopped on top of the
neighbouring plant.
Fixed: `trip <pid> <from plant id | bearing> [distance]` starts the approach
from that side (robot_client._route approach=). Pool daisies: from the orange
bucket's side, 4-5 m out (they are big). If the base is cut off anyway the
approach backs off 0.5 m and looks again.
Do: approach border plants across the border, from open ground, from well back.
But check what is there: 4 m due north of Pool daisy 3 put the robot against the
low curved wall by the small pot (12-29 afternoon), every turn refused - 3 m
worked. The route can snap the stand-off point to the driven tracks.

**The route used to end right next to the plant (12-29).**
The route goal was the driven-track point nearest the plant, and earlier visits
had driven right up to it, so the robot arrived 0.6 m from the pot.
Fixed: robot_client.stop_short - the route ends 1.8 m from the plant.

## Parking and turning

**Turn checks refuse turns near plants (12-28/29).**
Messages: "turning -40deg would pass 0.20 m from an obstacle", "turning -3deg
would pass 0.00 m" (a cell inside the footprint: false - low-sun shadow or
stones), "obstacle 0.49 m ahead" a little short of the park point (the plant or
border stones themselves).
Fixed: back up 0.4 m and retry; a small turn (<=15 deg) refused is retried with
the obstacle stop off; an obstacle stop within 0.3 m of the park point counts
as parked; the turn to the watering heading is retried once with the stop off;
the face turn after watering backs up 0.3 m first. A big plant's own leaves
can sit inside the 0.5 m stop distance of its park point (Pool daisy 3, three
times ~0.5 m short): within 0.7 m of the park point it creeps on with the
stop off (the park point is still 1.2 m from the plant's centre).
Until 12-29 14:00 the "stop off" retries in parking did nothing: drive_direct
switched the stop back on before driving. Fixed (obstacle_stop= argument);
the creep has worked since (Pool daisy 3, 0.55 m -> 0.03 m).
Do: plants are soft and close is the point - but never switch the stop off for
a long drive.

**Right wheel jams on turns on gravel (12-29).**
"stall cutoff: right wheel jammed" - several times this morning, mostly on
turns in place. Not dangerous; the next try usually works.
Fixed: the goto to the return start retries from where it stopped; the fill
job is retried once after a jam.
Do: retry once; if the same wheel keeps jamming, ask Ben to check it for a
stone.

**After a stall abort navigate may still say "a path is already running" (12-29).**
Cause: two controllers. GR6-AI saw the same "Fill with water" abort as the
planner. It backed up in the middle of the planner's leave, then restarted the
fill job, which replaced the planner's running leave job. Navigate kept
driving the leave path with no job attached and refused the fill turn.
Fixed: jobs refuses to start a job while one is running, and GR6-AI stands
down once another controller has started a job. The planner also stops
navigate (robot.clear_navigate) before the leave and before a fill retry.
Do: if a start is refused with "a job is already running", find out who
started that job before stopping it.

## Docking and GNSS

**Never turn GNSS off and on (12-28).**
It puts the xNAV into gx mode, which then rejected good GNSS for the rest of
the day (positions 2-12 m wrong). The return path and the planner no longer
pause GNSS (aruco_priority off). 12-29: six docks with GNSS on, all reached
the stand.
Do: keep GNSS, wheelspeed, aruco and vision all on. Vision map pool4 covers
the waterbutt and every plant except the green bucket (area1); there is no
automatic map switching.

**The xNAV goes wrong after standing still (12-29).**
Twice today (13:08, ~13:50), after 30-60 min parked at the stand, the position
jumped (55 m at worst, accuracy 1-2 m) as soon as the robot moved off, with
GNSS still RTK integer. Moving it on brings it back after a few minutes, or
Ben resets it. The leave aborts on cross-track error, so nothing is hit.
blended's real-time sim reproduces it from the RD file; the backward pass
doesn't (Ben investigating).
Do: before a trip after a long stop, check pos_acc and that vision agrees; if
the leave aborts on cross-track error right at the start, suspect this.

**Fill QC refusals (12-29).**
"10.3cm from ideal, exceeds the 8cm limit" and "not confident the butt is
empty yet" - the fill is skipped, the trip carries on. The QC limit is Ben's
to change.
