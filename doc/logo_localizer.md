# Localising on the wall logo

## Why

The opposite wall needs an anchor the cameras can see from across the room. An
ALVAR marker large enough for that is bigger than A3, and the only clear wall is
the one the logo is on. The logo is 130 cm wide, flat, high contrast and never
moves, which is everything a planar target needs to be -- it just is not a
fiducial.

It cannot be made into one either. ALVAR can *encode* a URL (`createMarker -3`,
`MARKER_CONTENT_TYPE_HTTP`), but on the detection side
`ar_track_alvar/src/Marker.cpp:1203` only fills in `data.id` for
`MARKER_CONTENT_TYPE_NUMBER`, and both the ROS nodes and the bundle XML address
markers purely by that integer. Separately, `marker_resolution` is one value for
the whole detector (`FindMarkerBundles.cpp:912`), so a high-capacity marker could
not share a node with the res-5 markers already in the room.

So: natural features. AKAZE against a reference image of the logo, RANSAC
homography, IPPE `solvePnP`, metric because the installed width is known.

## Running it

    roslaunch ar_test logo_localizer.launch image:=/link_5/image_raw debug:=true

`width` is the only measurement that sets the scale, and it means the width of
the ink, not of the file's white margin -- the reference is auto-cropped to its
ink before anything else happens, so the two agree by construction.

Publishes `~pose` (logo in the camera frame), `~quality` (inliers, residual,
orientation sigma) and a tf from the camera optical frame to `hvl_logo`.

## Scale and position, surveyed in vicon

`width` is the one number the whole thing rests on: monocular pose is exactly
linear in it, so a 1% error in `width` is a 1% error in every range forever.

It is not tape-measured. The artwork has no square corner to hook a tape on, and
a tape across it has ambiguous endpoints -- four defensible readings of the same
span spanned 1.291 m to 1.418 m. Instead the logo was **surveyed**: three
retroreflective markers stuck on the artwork, marked on a copy of the reference
PNG, read off `/vicon/markers` unlabelled, and fitted with a similarity
transform from ink pixels onto vicon. One fit gives the scale *and* the pose.

    m_per_px  2.71680e-4        ink 1.2965 x 0.8115 m
    room -> hvl_logo  t = [0.24743, 2.79077, 2.07050]
                      q = [0.698438, -0.024224, -0.022110, 0.714919]

Both live in `config/hvl_logo_survey.yaml`; `launch/hvl_logo_room.launch`
publishes the transform, and `scripts/survey_logo.py` regenerates both.

**It is good to about 0.5%**, i.e. 1.2965 +- 0.006 m. Vicon itself is sub-mm (sd
0.02-0.20 mm per marker over 200 frames, scale repeatable to 0.005% across five
runs); the error is how accurately the markers were stuck on the drawn
landmarks, which shows up as a 0.8% spread in the three pairwise px/mm ratios
and as 1.6-4.3 mm of fit residual.

Nothing below was constrained, so it is a real check on the correspondence and
the scale rather than a restatement of them: the artwork came out hung level to
**0.21 deg** about its own normal, with the wall normal at [-0.0655, -0.9976,
0.0232] and the logo centre 2.0705 m above the floor.

The weak axis is the plane's tilt out of vertical, which reads 1.35 deg. Three
near-coplanar markers barely constrain it -- a 4 mm placement error over their
0.4 m of vertical spread is already 0.6 deg. Treat it as "hung roughly plumb"
and let the division of labour stand: **vicon supplies position, the camera
supplies orientation** (it is good to 1.0-1.5 deg on a real frame).

Two things left on the table:

- `marker_standoff` is 0.0, meaning *not measured*. The fitted plane is the
  marker plane; the ink plane is one marker radius behind it along +Z_logo.
  The tracker solves for the ink plane, so the two disagree by ~1 cm until set.
- A better survey needs no hand-drawn dots at all: the markers are
  retroreflective and `link_5` is an IR camera with a projector, so they should
  appear as saturated blobs in the same frame as the logo. Detecting those
  blobs ties image pixels to vicon points directly, at vicon's accuracy. This
  could not be tested here because the robot was under a blanket.

The transparent border in the PNG (78 px left, 292 px top) is irrelevant --
`crop_to_ink()` bounds the artwork first, so the reference is always the ink.

### The stereo cross-check was wrong, and vicon settled it

`link_5/cam1` is the other half of a rectified D435i pair: identical K, R = I,
`P[3] = -19.222 = -fx*B`, so the factory baseline is 49.94 mm. Triangulating the
logo's own features against it is an independent, tape-free ruler, and it does
not agree with anything:

| method | implied ink width |
|---|---|
| vicon survey | **1.2965 m** |
| tape across one span | 1.290 m |
| AKAZE stereo features | 1.395 m |
| phase correlation, no features | 1.43 m |

The epipolar residual is |dy| ~ 0.10 px, so the pair really is rectified, and
the two stereo estimators share no code yet agree with each other. They are
nonetheless both wrong by 8-10%: **stereo triangulation on this unit reads far**,
a roughly 0.5-0.7 px constant disparity offset.

It could not be separated from a scale error using the logo alone -- the logo
spans only 10 cm of depth, so the lever arm is 0.5 px against 0.27 px of noise
and a free-offset fit is unconstrained (95% CI -3.4 .. -0.16 px). Vicon settled
it from outside. Two captures at clearly different ranges would separate it.

None of this touches the localiser, which is monocular and vicon-calibrated. It
matters only if something else ever takes metric depth from these stereo pairs.

## The direction of the transform

It publishes the logo as a child of the camera, which is what it measured, not
the camera as a child of the logo, which is what you want. A frame cannot have
two parents and the camera already hangs off the arm. Close the loop outside:
survey the logo in vicon once, publish that as a static transform, and then the
disagreement between (vicon -> logo -> camera) and the arm's forward kinematics
is the number worth watching.

## What it is good for, measured

`test_logo_tracker.py` renders synthetic views of the logo from known poses and
checks what comes back. On a 1280x720, 60 degree camera:

| distance | view        | position error | orientation |
|----------|-------------|----------------|-------------|
| 2 m      | any         | 2-4 mm         | < 0.5 deg   |
| 4 m      | any         | 3-5 mm         | < 0.9 deg   |
| 6 m      | 25-45 deg   | 3-6 mm         | < 0.3 deg   |
| 6 m      | square-on   | *refused*      | --          |
| 9 m      | 25 deg      | 10 mm          | 2.5 deg     |
| 9 m      | square-on   | *refused*      | --          |

Position is good everywhere. Orientation is not, and the reason is geometric:
a plane viewed square-on barely changes its image when you tip it, so from 6 m
a fit that reprojects to under a pixel can still have the normal wrong by 7
degrees. No amount of extra features fixes that. The node pushes the measured
residual back through the pose Jacobian and refuses the frame when the implied
orientation sigma goes over `max_rot_sigma_deg` (3 deg by default).

**Mounting advice falls straight out of that table: point the camera at the logo
from an angle, not square-on.** 25 degrees is plenty and costs nothing.

## On link_5, measured on a real frame

`link_5/cam0` is the D435i's `infra1/image_rect_raw` (already rectified, zero
distortion coefficients), 640x480 at fx = 385. At 2.70 m that leaves the logo
about **185 px wide**, which is small enough to matter: AKAZE will not resolve a
feature below a certain pixel footprint, and below it the frame's descriptors
stop agreeing with the reference's.

Against one captured frame from that camera, 10.4 degrees off square:

| upsample | result | sigma | cost |
|----------|--------|-------|------|
| 1x | **refused**, orientation ill conditioned | 4.9 deg | 38 ms |
| 2x | accepted, 2.685 m, 131 inliers, rms 0.64 px | 2.2 deg | 151 ms |
| 3x | accepted, 2.685 m, 196 inliers, rms 0.46 px | 1.4 deg | 312 ms |

The tape says 2.70 m, so the independent check is good to about 15 mm.

Upsampling adds no information; it moves the logo back into the scale band where
the detector works. It is done on the subscriber side on purpose -- raising the
camera's own resolution would cost bandwidth on the wifi bridge to the pi, which
is the scarcer resource. Hence `upsample:=3` and `max_rate:=3.0` in
`logo_localizer_platform.launch`.

Things that turned out not to be the problem: the sheen on the vinyl, the grey
wall instead of the reference's white background, and the camera being mounted
sideways. CLAHE on both images triples the feature count and does not improve
the pose at all, so it is not applied.

## Speed

~50 ms per frame at VGA, ~110 ms at 720p, on the desktop. Hence `max_rate` at
10 Hz by default; it is a room anchor, not a tracking loop. A Pi will be several
times slower -- rate-limit harder there, or run it only while parked.

## Checking it without a camera

    rosrun ar_test test_logo_tracker.py

Synthetic views only: no lens distortion, no motion blur, no real print and no
real lighting. It proves the geometry, the metre scale, the axis conventions and
every gate. If it fails, nothing on the wall will work either.

## Joining the room calibration

`logo_localizer_room.launch` runs the localiser on the main pc at one frame a
second and publishes the frame `calib_room.py` wants:

    camera -> {camera}_room  =  (camera -> logo) . (logo -> room)

The second factor is the vicon survey above, so `{camera}_room` is the **vicon
room origin**, not the logo. Pointing `~child_frame` at `{camera}_room` instead
would have been wrong twice: the logo frame is Y-up with Z out of the wall, so
it is 88.7 degrees from the Z-up frame the alvar cameras calibrate into, and
`calib_room.py:141` keeps only the yaw of what it reads — correct for a
gravity-aligned frame, and silently wrong for that one.

Checked on a real link_5 frame: `link_5_room -> link_5_hvl_logo` comes back as
`[0.247, 2.791, 2.070]` against the surveyed `room -> hvl_logo` of
`[0.247, 2.791, 2.071]`, same quaternion to six figures. The same frame reached
two ways, agreeing to a millimetre. That single frame puts the camera at
`(1.021, 0.139, 1.768)` m in the room, 2.68 m from the logo.

`~max_rate` throttles the CPU, not the wifi — rospy still receives every frame
and discards most. The launch file puts a `topic_tools/throttle` next to the
camera with `machine:=` and subscribes to the slow compressed topic here, which
is ~25 kB/s against a measured 127 kB/s. It also unsubscribes from
`camera_info` after the first message, since the intrinsics do not change.

See `doc/vicon_bodies.md` for the vicon side and for the one measurement still
missing on the link_3 / omron platform end.
