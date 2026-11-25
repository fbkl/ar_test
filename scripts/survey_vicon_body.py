#!/usr/bin/env python3
"""Freeze today's unlabelled vicon markers into a body definition.

Stick three or more retroreflective markers on something that matters -- the
wall logo, the omron platform -- and run this once. It reads /vicon/markers,
picks out the ones you point it at, and writes a YAML file that vicon_body_tf.py
can use to find that same constellation again on any later day, with no Nexus
labels and no subject model. One file per body, by design.

    # see what is in the volume first
    rosrun ar_test survey_vicon_body.py --list

    # the omron platform: a sphere around the three markers on its base
    rosrun ar_test survey_vicon_body.py --name omron_platform \
        --near -550 -1960 550 --radius 300 \
        --out $(rospack find ar_test)/config/vicon_bodies/omron_platform.yaml

    # the wall logo, in the frame the vicon survey already fixed for it
    rosrun ar_test survey_vicon_body.py --name hvl_logo_vicon \
        --near 350 2780 1820 --radius 1000 \
        --frame-from $(rospack find ar_test)/config/hvl_logo_survey.yaml \
        --frame-key hvl_logo \
        --out $(rospack find ar_test)/config/vicon_bodies/hvl_logo.yaml

WHICH FRAME THE MARKERS GET STORED IN is the only real choice here, and it
decides what the published tf means:

  --frame room      (default) the body frame IS the room frame as of today, so
                    room -> body comes out as identity now and reads as "how
                    far this thing has moved since the survey" from then on.
                    Right for the omron platform, which is parked, not fixed.
  --frame centroid  origin at the marker centroid, axes from the markers'
                    own spread. Arbitrary but stable; use it when the body has
                    no better frame and you want one that does not drift with
                    the room.
  --frame-from F    take the pose out of an existing survey file. For the logo
                    this makes room -> hvl_logo_vicon the live vicon version of
                    the static transform in hvl_logo_survey.yaml, so the two
                    can be compared directly and the comparison means something.

--near is in VICON MILLIMETRES, the numbers --list prints, not metres and not
the room frame. Everything written out is metres in the room frame.
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vicon_bodies import (Body, check_ambiguity, dump_body, kabsch,  # noqa: E402
                          mat_from_quat, quat_xyzw, separation)


def collect(topic, n_frames, timeout, cluster_mm=20.0, present=0.3):
    """Cluster the unlabelled markers over n_frames. Returns (mm positions, sd)."""
    import rospy
    from vicon_bridge.msg import Markers
    acc = []

    def cb(m):
        if len(acc) < n_frames:
            acc.append([(k.translation.x, k.translation.y, k.translation.z)
                        for k in m.markers if not k.marker_name and not k.occluded])

    rospy.init_node("survey_vicon_body", anonymous=True)
    rospy.Subscriber(topic, Markers, cb, queue_size=50)
    t0 = rospy.get_time()
    while not rospy.is_shutdown() and len(acc) < n_frames and rospy.get_time() - t0 < timeout:
        rospy.sleep(0.02)
    if not acc:
        sys.exit("no frames on %s -- is Nexus in Live mode? "
                 "see reference_vicon_nexus_startup" % topic)

    # Greedy clustering against running centroids, NOT rounding onto a grid: a
    # marker sitting near a cell boundary lands in two cells and comes out as
    # two bodies 0.2 mm apart, which then matches a template twice.
    cent, members = [], []
    for f in acc:
        for p in f:
            p = np.asarray(p, float)
            if cent:
                k = int(np.argmin(np.linalg.norm(np.array(cent) - p, axis=1)))
                if np.linalg.norm(cent[k] - p) < cluster_mm:
                    members[k].append(p)
                    cent[k] = np.mean(members[k], 0)
                    continue
            cent.append(p)
            members.append([p])
    keep = [(len(v), np.mean(v, 0), np.std(v, 0)) for v in members
            if len(v) > present * len(acc)]
    keep.sort(key=lambda c: (-c[0], c[1][0]))
    print("%d frames; %d stable unlabelled markers" % (len(acc), len(keep)))
    for i, (c, mu, sd) in enumerate(keep):
        print("  [%d] n=%4d  (%9.2f, %9.2f, %9.2f) mm   sd (%.2f, %.2f, %.2f)"
              % (i, c, mu[0], mu[1], mu[2], sd[0], sd[1], sd[2]))
    return np.array([mu for _, mu, _ in keep]), np.array([sd for _, _, sd in keep])


def centroid_frame(X):
    """Origin at the centroid; X along the widest spread, Z along the thinnest.

    For a flat constellation the thinnest direction is the plane normal, so this
    is 'lie in the body's own plane' without saying so. Sign of Z is pinned by
    requiring a right-handed frame, and the sign of X by pointing it at the
    marker furthest from the centroid, so the same markers always give the same
    frame rather than one that flips between surveys.
    """
    c = X.mean(0)
    U, S, Vt = np.linalg.svd(X - c)
    ax = Vt[0]
    far = X[np.argmax(np.linalg.norm(X - c, axis=1))] - c
    if np.dot(ax, far) < 0:
        ax = -ax
    az = Vt[2]
    ay = np.cross(az, ax)
    ay /= np.linalg.norm(ay)
    az = np.cross(ax, ay)
    return np.column_stack([ax, ay, az]), c


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", help="body name, and the tf frame unless --frame-name")
    ap.add_argument("--frame-name", default=None, help="tf child frame, if not --name")
    ap.add_argument("--parent", default="room")
    ap.add_argument("--list", action="store_true",
                    help="just print what is in the volume and stop")
    ap.add_argument("--near", type=float, nargs=3, metavar=("X", "Y", "Z"),
                    help="centre of the selection sphere, VICON MILLIMETRES")
    ap.add_argument("--radius", type=float, default=300.0, help="mm")
    ap.add_argument("--pick", type=int, nargs="+",
                    help="select by the [i] indices --list prints, instead of --near")
    ap.add_argument("--frame", choices=["room", "centroid"], default="room")
    ap.add_argument("--frame-from", default=None,
                    help="YAML with translation/rotation_xyzw to use as the body frame")
    ap.add_argument("--frame-key", default=None, help="top-level key inside --frame-from")
    ap.add_argument("--topic", default="/vicon/markers")
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--room-in-map", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    help="where the room frame sits in the vicon frame, metres")
    ap.add_argument("--tol-mm", type=float, default=4.0)
    ap.add_argument("--note", default="")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    V_mm, sd_mm = collect(args.topic, args.frames, args.timeout)
    if args.list:
        return 0
    if not args.name:
        sys.exit("--name is required unless --list")

    if args.pick:
        sel = np.array(args.pick)
    elif args.near:
        d = np.linalg.norm(V_mm - np.array(args.near), axis=1)
        sel = np.flatnonzero(d <= args.radius)
    else:
        sys.exit("pick the markers with --near/--radius or --pick (or --list first)")
    if len(sel) < 3:
        sys.exit("%d marker(s) selected, need at least 3 for a pose" % len(sel))

    # Sorted so a re-survey of the same markers writes the same order, which is
    # what lets the old and new files be diffed line by line.
    sel = sel[np.lexsort((V_mm[sel][:, 2], V_mm[sel][:, 1], V_mm[sel][:, 0]))]
    X = V_mm[sel] / 1000.0 - np.array(args.room_in_map)       # room frame, metres
    print("\nselected %d markers (room frame, m):" % len(sel))
    for i, p in zip(sel, X):
        print("  [%d]  %9.5f %9.5f %9.5f   sd %.2f %.2f %.2f mm"
              % (i, p[0], p[1], p[2], sd_mm[i][0], sd_mm[i][1], sd_mm[i][2]))
    D = np.linalg.norm(X[:, None] - X[None], axis=-1)
    print("pairwise distances, mm:")
    for i in range(len(X)):
        for j in range(i + 1, len(X)):
            print("  %d-%d  %8.2f" % (i, j, 1000 * D[i, j]))

    if args.frame_from:
        import yaml
        with open(args.frame_from) as f:
            d = yaml.safe_load(f)
        if args.frame_key:
            d = d[args.frame_key]
        R = mat_from_quat(d["rotation_xyzw"])
        t = np.asarray(d["translation"], float)
        src = "%s%s" % (os.path.basename(args.frame_from),
                        (":" + args.frame_key) if args.frame_key else "")
    elif args.frame == "centroid":
        R, t = centroid_frame(X)
        src = "centroid + principal axes of the markers themselves"
    else:
        R, t = np.eye(3), np.zeros(3)
        src = "the room frame as of this survey (room -> body is identity now)"

    markers_body = (X - t) @ R                      # R.T @ (x - t), vectorised
    print("\nbody frame: %s" % src)

    # The tolerance is not a taste setting. Too loose and the constellation
    # matches a permutation of itself, which for a near-isoceles triangle is a
    # 180 degree flip that nothing downstream would notice. So cap it at half
    # the symmetry margin rather than writing out a file that is quietly unsafe.
    sep_mm = 1000.0 * separation(markers_body)
    tol_mm = args.tol_mm
    if np.isfinite(sep_mm):
        print("\nsymmetry margin: %.2f mm" % sep_mm)
        if tol_mm > 0.5 * sep_mm:
            tol_mm = max(0.5 * sep_mm, 0.2)
            print("  tolerance capped %.1f -> %.2f mm, or this body could come "
                  "back permuted" % (args.tol_mm, tol_mm))
        if sep_mm < 5.0:
            print("  !! This constellation is nearly symmetric. It works, but with")
            print("     no margin for a vicon camera being knocked. Move one marker")
            print("     ~2 cm, re-survey, and the margin goes to centimetres.")
    else:
        print("\nsymmetry margin: none needed (fully scalene)")
    # Floored to the four decimals dump_body writes, so what lands in the file
    # is the tolerance that was checked and not a rounded-up copy of it.
    tol = np.floor(tol_mm) / 1000.0 if tol_mm >= 1.0 else np.floor(tol_mm * 1e4) / 1e7
    tol_mm = 1000.0 * tol
    bad = check_ambiguity(markers_body, tol)
    if bad:
        print("  STILL AMBIGUOUS at %.2f mm: %s" % (tol_mm, [b[0] for b in bad]))
        print("  vicon_body_tf.py will fall back to continuity, which holds only")
        print("  while the body stays in view. Move a marker and re-survey.")
    else:
        print("  unambiguous at %.2f mm" % tol_mm)

    # Sanity: the fit of the template onto the very points it came from.
    Rf, tf_ = kabsch(markers_body, X)
    res = np.linalg.norm(X - (markers_body @ Rf.T + tf_), axis=1)
    print("self-fit residual: %s mm (should be ~0)" % np.round(1000 * res, 3).tolist())

    body = Body(args.name, markers_body, parent=args.parent,
                frame=args.frame_name or args.name, reference=(R, t),
                tol_m=tol, note=args.note,
                surveyed=time.strftime("%Y-%m-%d %H:%M:%S"),
                room_in_map=args.room_in_map)
    q = quat_xyzw(R)
    print("\n%s -> %s" % (body.parent, body.frame))
    print("  translation %.6f %.6f %.6f" % tuple(t))
    print("  rotation    %.6f %.6f %.6f %.6f" % tuple(q))

    header = ("Surveyed %s by scripts/survey_vicon_body.py.\n"
              "Body frame: %s\n"
              "Regenerate with the same --near/--pick if the markers are ever "
              "replaced.\nSee doc/vicon_bodies.md." % (body.surveyed, src))
    text = dump_body(body, header)
    if args.out:
        d = os.path.dirname(args.out)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        with open(args.out, "w") as f:
            f.write(text)
        print("\nwrote %s" % args.out)
    else:
        print("\n" + "-" * 70)
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
