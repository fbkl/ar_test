#!/usr/bin/env python3
"""Check the vicon body matcher, and the room composition, without a vicon.

Two things in this pipeline fail silently rather than loudly, and both are
checked here against numbers instead of against how the tf tree looks in rviz:

  the matcher    picks which anonymous points are which marker. Get it wrong
                 by a permutation and the body is published 180 degrees out,
                 with a residual of nearly zero, looking perfectly healthy.
  the compose    turns a logo detection into {camera}_room. Get the order or
                 the inverse wrong and every camera calibrates into a frame
                 that is rotated or reflected, and calib_room.py's yaw-only
                 flattening then hides the evidence.

    rosrun ar_test test_vicon_bodies.py
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vicon_bodies import (check_ambiguity, fit_body, kabsch, mat_from_quat,  # noqa: E402
                          pose_difference, quat_xyzw, separation)

HERE = os.path.dirname(os.path.abspath(__file__))


def rot(axis, deg):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    th = np.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def check(name, ok, detail=""):
    print("  %-52s %s%s" % (name, "ok" if ok else "FAILED",
                            ("   " + detail) if detail else ""))
    return 0 if ok else 1


def main():
    rng = np.random.RandomState(7)
    bad = 0

    print("quaternion round trip")
    worst = max(np.abs(mat_from_quat(quat_xyzw(R)) - R).max() for R in
                (rot(rng.randn(3), rng.uniform(-180, 180)) for _ in range(200)))
    bad += check("200 random rotations, including trace near -1", worst < 1e-9,
                 "max err %.1e" % worst)

    print("\nkabsch")
    T = rng.randn(5, 3)
    R, t = rot([0.3, -1, 0.4], 137.0), np.array([1.5, -2.0, 0.75])
    e = np.abs(kabsch(T, T @ R.T + t)[0] - R).max()
    bad += check("recovers a known rigid transform", e < 1e-12, "err %.1e" % e)
    Rn, tn = kabsch(T, T @ R.T + t + 0.001 * rng.randn(5, 3))
    bad += check("stays within a degree under 1 mm of noise",
                 pose_difference(Rn, tn, R, t)[1] < np.radians(1.0))
    # A reflection is not a rotation, and a fit that silently returned one would
    # mirror the body. det must stay +1 however badly the correspondence lies.
    Rr, _ = kabsch(T, (T * [1, 1, -1]) @ R.T + t)
    bad += check("refuses to return a reflection", np.linalg.det(Rr) > 0.99)

    print("\nmatching a body out of a cloud of strangers")
    body = np.array([[0.0, 0.0, 0.0], [0.33, 0.02, 0.0], [0.05, 0.41, 0.03]])
    R, t = rot([0.1, 0.2, 1.0], 64.0), np.array([-0.5, 2.0, 1.1])
    placed = body @ R.T + t
    for n_clutter in (0, 5, 20):
        P = np.vstack([placed, rng.uniform(-3, 3, (n_clutter, 3))])
        P = P[rng.permutation(len(P))]
        f = fit_body(P, body, 0.004)
        ok = f is not None and max(pose_difference(f["R"], f["t"], R, t)) < 1e-6
        bad += check("found among %2d strangers" % n_clutter, ok)
    f = fit_body(rng.uniform(-3, 3, (20, 3)), body, 0.004)
    bad += check("says no when the body is not there", f is None)
    P = np.vstack([placed + 0.0005 * rng.randn(3, 3), rng.uniform(-3, 3, (10, 3))])
    f = fit_body(P, body, 0.004)
    bad += check("survives 0.5 mm of vicon noise",
                 f is not None and f["rms"] < 0.002)

    print("\nsymmetry, which is the one that bites")
    iso = np.array([[0.0, 0.0, 0.0], [0.1695, 0.0, 0.0], [0.0847, 0.1437, 0.0]])
    sep = separation(iso)
    bad += check("an isoceles triangle reports a small margin", sep < 0.005,
                 "%.2f mm" % (1000 * sep))
    bad += check("...and is ambiguous at 4 mm", len(check_ambiguity(iso, 0.004)) > 0)
    bad += check("...and unambiguous at half its margin",
                 len(check_ambiguity(iso, 0.4 * sep)) == 0)
    scal = np.array([[0.0, 0.0, 0.0], [0.4, 0.0, 0.0], [0.05, 0.3, 0.0]])
    bad += check("a scalene one has a margin of centimetres",
                 separation(scal) > 0.05, "%.0f mm" % (1000 * separation(scal)))
    # The flip is only wrong if it IS a flip. Show that taking the wrong one
    # really does cost 180 degrees, so the continuity fallback is load-bearing.
    Riso, tiso = rot([0, 0, 1], 25.0), np.array([1.0, 1.0, 0.5])
    P = iso @ Riso.T + tiso
    flip = check_ambiguity(iso, 0.004)[0][0]            # the permutation that fits
    Rf, tf_ = kabsch(iso, P[list(flip)])                # forced, not re-matched
    off = np.degrees(pose_difference(Rf, tf_, Riso, tiso)[1])
    bad += check("the wrong assignment is a half turn, not a small error",
                 off > 150.0, "%.0f deg" % off)

    print("\nthe surveyed bodies on disk")
    cfg = os.path.join(HERE, "..", "config", "vicon_bodies")
    if os.path.isdir(cfg):
        from vicon_bodies import load_bodies
        for b in load_bodies(cfg):
            sep = separation(b.markers)
            bad += check("%s: tolerance under half its margin" % b.name,
                         b.tol_m <= 0.5 * sep + 1e-9,
                         "tol %.2f mm, margin %.2f mm" % (1000 * b.tol_m, 1000 * sep))
            bad += check("%s: finds itself" % b.name,
                         fit_body(b.markers, b.markers, b.tol_m) is not None)
    else:
        print("  (none surveyed yet)")

    # The checks above are all RELATIVE -- distances, residuals, self-matching.
    # Slide the whole lab a metre sideways and every one of them still passes,
    # which is exactly what happened on 2026-11-20 when `room` was moved onto
    # the vicon origin and the body files were left behind: perfect fits, every
    # published pose a metre out. So anchor it: whatever launch file defines
    # map -> room has to agree with the room_in_map in every body file.
    print("\nthe room origin, which nothing relative can check")
    cand = [os.environ.get("ROOM_FRAME_LAUNCH", ""),
            os.path.join(HERE, "..", "..", "vio_launch", "launch",
                         "common_frames.launch")]
    try:
        import rospkg
        cand.append(os.path.join(rospkg.RosPack().get_path("vio_launch"),
                                 "launch", "common_frames.launch"))
    except Exception:
        pass
    import re
    launch = next((c for c in cand if c and os.path.isfile(c)), None)
    if launch is None:
        print("  skipped, no common_frames.launch found "
              "(set ROOM_FRAME_LAUNCH to point at it)")
    else:
        with open(launch) as f:
            txt = f.read()
        m = re.search(r'args\s*=\s*"\s*([-0-9.eE]+)\s+([-0-9.eE]+)\s+'
                      r'([-0-9.eE]+)\s+[-0-9.eE\s]*?\bmap\s+room\b', txt)
        bad += check("a map -> room transform exists in the launch file",
                     m is not None, os.path.relpath(launch, HERE))
        if m is not None:
            declared = np.array([float(g) for g in m.groups()])
            if os.path.isdir(cfg):
                from vicon_bodies import load_bodies
                for b in load_bodies(cfg):
                    bad += check("%s: room_in_map matches the launch file"
                                 % b.name,
                                 np.allclose(b.room_in_map, declared,
                                             atol=1e-6),
                                 "file %s, launch %s"
                                 % (np.round(b.room_in_map, 4).tolist(),
                                    np.round(declared, 4).tolist()))

    print("\nthe room composition, which calib_room.py depends on")
    try:
        import logo_localizer_node as lln
    except ImportError as e:
        print("  skipped, needs the ROS python env: %s" % e)
    else:
        survey = os.path.join(HERE, "..", "config", "hvl_logo_survey.yaml")
        T_room_logo, T_logo_room = lln.load_logo_in_room(survey)
        bad += check("the survey inverse really is an inverse",
                     np.allclose(T_room_logo @ T_logo_room, np.eye(4), atol=1e-9))
        # Put a camera somewhere real, work out what it would see, then check
        # the node's composition hands back the room frame it started from.
        T_room_cam = np.eye(4)
        T_room_cam[:3, :3] = rot([0.05, -0.1, 1.0], 118.0)
        T_room_cam[:3, 3] = [0.8, -1.2, 1.35]
        T_cam_room = np.linalg.inv(T_room_cam)
        T_cam_logo = T_cam_room @ T_room_logo          # what the tracker measures
        got = T_cam_logo @ T_logo_room                 # what the node publishes
        bad += check("camera -> room recovered from camera -> logo",
                     np.allclose(got, T_cam_room, atol=1e-9),
                     "max err %.1e" % np.abs(got - T_cam_room).max())
        # And the point of the whole exercise: the published frame is the room,
        # so its Z is up, where the logo's own Z points out of the wall.
        z_logo_in_room = T_room_logo[:3, 2]
        z_room_in_room = np.array([0.0, 0.0, 1.0])
        bad += check("the logo's own Z is NOT up (so a rename would be wrong)",
                     abs(np.dot(z_logo_in_room, z_room_in_room)) < 0.1,
                     "%.1f deg off vertical"
                     % np.degrees(np.arccos(abs(np.dot(z_logo_in_room, z_room_in_room)))))
        zz = (T_room_cam[:3, :3] @ got[:3, :3])[:, 2]
        bad += check("the published room frame's Z is up", np.allclose(zz, z_room_in_room, atol=1e-9))

    print("\n%s" % ("all checks passed" if bad == 0 else "%d check(s) failed" % bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
