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
