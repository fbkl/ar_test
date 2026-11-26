# Things vicon can see but cannot name

Nexus labels a marker only when it belongs to a subject in the model. The
markers stuck on the wall logo and on the omron platform belong to nothing, so
they arrive on `/vicon/markers` with an empty `marker_name`, in no particular
order, mixed in with every other stray marker in the volume. There is no
identity in the message at all — just a cloud of anonymous millimetre points.

This is the missing label, done without a Nexus model: store the constellation,
find it again by its pairwise distances, fit a pose to it.

```
survey_vicon_body.py   once, per body       ->  config/vicon_bodies/*.yaml
vicon_body_tf.py       whenever vicon is on ->  tf: room -> <body>
tf_compare.py          alongside            ->  how far from where it was
vicon_bodies.py        the geometry, no ROS ->  test_vicon_bodies.py
```

## What is surveyed

Both on 2026-11-19, with eight unlabelled markers in the volume (three on the
logo, three on the platform, two strays on the robot):

| body | markers | where its frame is | fit residual |
|---|---|---|---|
| `hvl_logo_vicon` | 3, span 0.49–1.29 m | the logo frame from `hvl_logo_survey.yaml` | 0.01–0.06 mm |
| `omron_platform` | 3, span 0.17–0.24 m | the room frame as of the survey | 0.01–0.06 mm |

Live, against their own surveyed poses, over 120 samples:

```
logo_watchdog     0.22 +- 0.16 mm   0.045 +- 0.032 deg
platform_parked   0.78 +- 0.44 mm   0.027 +- 0.012 deg
```

That is the noise floor, not an accuracy figure — both sides are vicon. The
platform reads worse in translation only because its markers span 17 cm where
the logo's span 1.3 m, so the same angular noise turns into more millimetres.

## The frame question, which decides what the tf means

`--frame room` (the default, and what the platform uses) stores the markers in
room coordinates as surveyed. `room -> omron_platform` is then identity on
survey day, and afterwards reads as **how far the thing has been moved**. For
something parked on extended feet that is exactly the useful readout.

`--frame-from <survey.yaml>` stores them in a frame somebody already
established. The logo uses this, so `room -> hvl_logo_vicon` is the *live vicon
version* of the static transform in `hvl_logo_room.launch`, and subtracting the
two is meaningful instead of being a coincidence.

`--frame centroid` is the fallback when there is no better frame: origin at the
marker centroid, axes from the markers' own spread. Arbitrary, but stable
across re-surveys.

## Symmetry is the failure mode, and it is silent

Pairwise distances cannot tell a constellation from a permutation of itself. A
scalene triangle is safe. A nearly isoceles one is not, and the wrong
assignment is not a small error — it is a **180 degree flip** with a residual
of nearly zero, which looks perfectly healthy in rviz.

The three markers on the omron platform are 236.3 / 167.3 / 169.5 mm. The two
legs differ by 2.2 mm, so any tolerance loose enough for real vicon noise
admits both assignments. `survey_vicon_body.py` computes the **symmetry
margin** — the smallest distance error under which some other assignment
becomes consistent — and caps the stored tolerance at half of it:

```
symmetry margin: 2.19 mm
  tolerance capped 4.0 -> 1.09 mm, or this body could come back permuted
```

1 mm of slack against 0.03 mm of vicon noise is still plenty, so it works. But
there is no margin left for a vicon camera being knocked. **Move one of the
three platform markers about 2 cm and re-survey** and the margin goes from
2 mm to centimetres. The logo's margin is 304 mm, which is what a properly
scalene set looks like.

When the margin cannot be made safe, the node falls back to continuity: among
assignments that fit equally well it takes the one nearest the pose it saw
last. That holds only while the body stays in view, so a body that is moved
while occluded can come back flipped. It says so in the log when it happens.

## Units and frames, because this bit already bit once

Vicon reports **millimetres in its own world frame**. Everything here is
**metres in `room`**, which sits at vicon `(0, 0, 0)`. That offset is stored in
each body file as `room_in_map`, not in a launch parameter, because a template
surveyed in one frame and matched in another fits *perfectly* and publishes a
pose a metre out — with a sub-millimetre residual reporting how well it did it.

## Joining up with the cameras

`calib_room.py` reads `{camera}_room <- {camera}_localmap` and publishes the
inverse as `room -> {camera}_localmap`. So `{camera}_room` is whatever each
camera thinks the room is, and until now the two cameras thought different
things: link_5 had the logo, link_3 had an AR bundle on the platform, and
nothing tied them together.

Now both can mean the vicon origin.

- **link_5, via the logo.** `logo_localizer_room.launch` composes
  `camera -> {camera}_room = (camera -> logo) . (logo -> room)`, the second
  factor being the vicon survey. That is the node's **default output**, so it
  behaves like the alvar room bundle and nothing downstream rotates anything;
  `~output:=logo` gets the raw logo frame instead and `~output:=both` gets the
  pair. It also publishes `ar_pose_marker`, because `calib_room.py` refuses to
  calibrate unless that topic has carried a marker within the last second, and
  `ar_visibility.py` reads it to tell "alvar is down" from "marker out of
  view". Renaming the logo's own frame to
  `{camera}_room` would *not* have worked: the logo frame is Y-up with Z out of
  the wall, 88.7 degrees from vertical, and `calib_room.py:141` keeps only the
  yaw of what it reads — which is sound for a gravity-aligned frame and quietly
  wrong for that one. `test_vicon_bodies.py` checks both ends.

  Verified on a real link_5 frame: `link_5_room -> link_5_hvl_logo` came back
  as `[0.247, 2.791, 2.070]`, `q = [0.698, -0.024, -0.022, 0.715]`, against the
  surveyed `room -> hvl_logo` of `[0.247, 2.791, 2.071]` with the same
  quaternion. Same frame, reached two ways, agreeing to a millimetre. That one
  frame puts the camera at `(1.021, 0.139, 1.768)` m in the room, 2.68 m from
  the logo, looking along `[0.23, 0.97, 0.07]`.

- **link_3, via the platform — not closed yet.** Vicon now fixes
  `room -> omron_platform` to a fraction of a millimetre, but nothing yet fixes
  `omron_platform -> the AR bundle`: the three markers are *around* the AR
  marker, and how far around has not been measured. See below.

## The one measurement still missing

The platform's three markers make a square corner: 89.12 degrees, sides 167.3
and 169.5 mm, diagonal 236.3. That is what three corners of a 167 mm square
look like. **If** they are the corners of a square concentric with the AR
marker, then in the room frame

```
AR marker centre     0.4040  -1.9627   0.5250  m
missing 4th corner   0.3202  -1.9623   0.4391  m
plane normal        [-0.0266, -0.9994,  0.0223]
```

and the marker plane is parallel to the wall to within 2.2 degrees, which is a
believable thing for a parked platform to be. That is a hypothesis about where
the markers were stuck, not a measurement, so it is written here and not in
`bundles/room_vicon.xml`.

Two ways to settle it:

1. Say where the markers went relative to the printed marker, and the bundle's
   vicon coordinates drop straight into `room_vicon.xml`, which already expects
   exactly that (its marker 0 is a virtual marker at the vicon origin, so the
   pose alvar publishes needs no registration at all).
2. Pose the arm so **link_3 sees the logo and the AR bundle in the same frame**.
   Vision then gives `bundle -> logo` directly, vicon gives `room -> logo` and
   `room -> omron_platform`, and `omron_platform -> bundle` falls out with no
   hand measurement and no calibration. This needs nothing new built except the
   arm pose.

## Running it

```
roslaunch ar_test vicon_bodies.launch            # needs vicon; runs on the pc
roslaunch ar_test logo_localizer_room.launch camera_name:=link_5 machine:=<pi>
roslaunch ar_test vicon_vs_vision.launch
rosservice call /link_5/calib
```

`logo_localizer_room.launch` runs the localiser on the main pc, which is fine
because the wall does not move and one frame a second is plenty. What is not
fine is pulling a 30 Hz raw stream over the wifi to do it — `~max_rate`
throttles the CPU, not the link — so a `topic_tools/throttle` goes next to the
camera with `machine:=` and only the throttled compressed frames cross the hop. The node also hangs up on
`camera_info` after the first message, which is another 15% of the link saved.

## Re-surveying

```
rosrun ar_test survey_vicon_body.py --list
rosrun ar_test survey_vicon_body.py --name omron_platform \
    --near -568 -1962 554 --radius 250 \
    --out $(rospack find ar_test)/config/vicon_bodies/omron_platform.yaml
```

`--near` is in vicon millimetres, the numbers `--list` prints. One file per
body, rewritten whole each run, so a re-survey clobbers one body's notes rather
than everyone's. Then run `test_vicon_bodies.py`, which checks the files on
disk as well as the geometry.

## From three retroreflective markers to a bundle marker

What vicon gives you is three dots on a platform. What `room_vicon.xml` wants is
the four corners of a printed 13 cm alvar marker, in vicon coordinates. Getting
from one to the other is four steps, and only three of them have a unique answer.

Worked for the omron platform, 2026-11-25, from `config/vicon_bodies/omron_platform.yaml`:

1. **Find the right-angle vertex.** Three corners of a square give two short
   legs and one long diagonal. Here: 16.726, 16.949 and 23.629 cm, so the
   diagonal runs P0..P1 and the corner is P2. Nominal spacing was 17 cm, so the
   legs are 2.7 mm and 0.5 mm short and the corner is 89.12 deg: sticker slop.
2. **Centre = midpoint of the diagonal.** `0.5 * (P0 + P1)` =
   `(-59.6037, -196.2659, 52.5033)` cm. This is the robust one; it uses only the
   two diagonal markers and does not care that the legs disagree with the nominal.
3. **Build an exact orthonormal in-plane frame.** Do not Gram-Schmidt, because
   that privileges whichever leg you put first and dumps all the error onto the
   second. Stack the two normalised legs as columns of a 3x2 matrix, take the
   SVD, and multiply `U @ Vt`: that is the nearest orthonormal pair, and it
   splits the 0.88 deg of non-squareness evenly (0.441 deg each). Name the axis
   closest to +z `up`, flip it to point up, and set `normal = right x up` with
   the sign chosen so the normal faces the vicon origin, since that is where the
   arm and the cameras are.
4. **Corners at centre +/- 6.5 cm along each axis**, in alvar's order.

The order is not a matter of taste. `MultiMarker::PointCloudCorners3d`
(`MultiMarker.cpp:259`) is the function alvar uses to generate bundle corners
from a pose, and it goes `j0 (-,-)`, `j1 (+,-)`, `j2 (+,+)`, `j3 (-,+)` in the
marker's own right/up axes: counterclockwise, seen from in front of the marker.
A cyclic shift of those four lines is a 90 deg rotation of the marker about its
own normal, so the list is not interchangeable.

Watch out for two traps in that file. `PointCloudCorners3d` has its `j == 0`
assignments commented out and leaves corner 0 at `(0, 0)` with an `int zzzz = 2;`
in place of the code, so a bundle alvar *saves* has a broken first corner.
And `LoadXML` (`MultiMarker.cpp:153`) reads exactly `markers="N"` entries and
silently drops the rest, so that attribute has to match the number of
`<marker>` elements or markers vanish with no warning at all.

### The part no measurement can settle

Steps 1 to 4 pin down the plane, the centre, the size and the winding. They
cannot tell you **which physical corner is alvar's corner 0**, because that is
set by how the printout is rotated on the platform and the retroreflective
markers were stuck on without reference to the printed pattern. Three of the
four candidates are wrong by a multiple of 90 deg about the normal.

Calibrate, then look. A wrong start corner rotates the whole camera by 90 or
180 deg about `[+0.027, +0.999, -0.022]`; rviz makes that obvious and
`tf_compare.py` reports tens of degrees instead of tenths. The four candidates
for marker 11, in order, so nobody has to recompute them:

```
as shipped (0 deg)              rotated 90 deg
-53.07 -196.58  46.05           -66.06 -196.24  45.96
-66.06 -196.24  45.96           -66.14 -195.95  58.96
-66.14 -195.95  58.96           -53.14 -196.29  59.04
-53.14 -196.29  59.04           -53.07 -196.58  46.05

rotated 180 deg                 rotated 270 deg
-66.14 -195.95  58.96           -53.14 -196.29  59.04
-53.14 -196.29  59.04           -53.07 -196.58  46.05
-53.07 -196.58  46.05           -66.06 -196.24  45.96
-66.06 -196.24  45.96           -66.14 -195.95  58.96
```

And the assumption that survives all four: that the 17 cm retro square is
**concentric** with the 13 cm printed marker. If the stickers were not centred
on it, every camera calibrated through this marker inherits the same rigid
offset, and nothing in the residuals will say so. It is the same class of error
as the old `room` at `(-1, 0, 0)`: invisible to anything that only measures
relative geometry.
