#!/usr/bin/env python3
"""Check the logo tracker's geometry without a camera, a wall or a roscore.

A synthetic view is built by projecting the logo's own corners through a chosen
ground-truth pose and warping the reference image into that quadrilateral. The
tracker then has to recover the pose it was built from. What this proves is the
whole chain -- features, matching, homography, IPPE, the metre scale and the
sign of the Y axis -- against a number, rather than against how it looks.

What it does not prove: anything about lens distortion (the warp is pinhole),
motion blur, or how the real print and the real lighting behave. Those need the
camera. But if this fails, nothing on the wall will work either.

    rosrun ar_test test_logo_tracker.py
    ./test_logo_tracker.py --reference ../markers/hvl_robotics_logo.png
"""
import argparse
import os
import sys

import cv2
import numpy as np

from logo_tracker import LogoTracker, load_reference

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_REF = os.path.join(HERE, "..", "markers", "hvl_robotics_logo.png")

WIDTH_M = 1.30  # the installed logo


def camera(width=1280, height=720, fov_deg=60.0):
    f = (width / 2.0) / np.tan(np.radians(fov_deg) / 2.0)
    K = np.array([[f, 0, width / 2.0],
                  [0, f, height / 2.0],
                  [0, 0, 1.0]])
    return K, np.zeros((1, 5)), (width, height)


def synthesize(tracker, K, D, size, rvec, tvec, bg=235):
    """Render the logo as a camera at (rvec, tvec) would see it."""
    w_m, h_m = tracker.width_m, tracker.height_m
    # Same corner order as tracker.ref_corners_px: TL, TR, BR, BL in image terms,
    # which in the logo frame means +Y up, so top is +h/2.
    obj = np.array([[-w_m / 2,  h_m / 2, 0],
                    [ w_m / 2,  h_m / 2, 0],
                    [ w_m / 2, -h_m / 2, 0],
                    [-w_m / 2, -h_m / 2, 0]], dtype=np.float64)
    dst, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    H = cv2.getPerspectiveTransform(tracker.ref_corners_px.reshape(4, 2).astype(np.float32),
                                    dst.reshape(4, 2).astype(np.float32))
    # A flat grey background rather than white: a real wall is not paper, and it
    # keeps the logo's own white from blending into an infinite plane.
    frame = np.full((size[1], size[0]), bg, dtype=np.uint8)
    warped = cv2.warpPerspective(tracker.ref_gray, H, size, flags=cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_TRANSPARENT, dst=frame.copy())
    return warped


def face_on():
    """Rotation of the logo frame as seen by a camera looking straight at it.

    The logo frame is X right, Y up, Z out of the wall (the same convention
    ArUco and ALVAR use for a marker). A camera in front of the wall has its own
    Z pointing *into* the wall and its Y pointing down, so the two frames differ
    by half a turn about X. Identity here would mean looking at the back of the
    logo, which is how the first version of this test rendered it mirrored.
    """
    return cv2.Rodrigues(np.array([np.pi, 0.0, 0.0]))[0]


def rot_error_deg(rvec_a, rvec_b):
    Ra = cv2.Rodrigues(np.asarray(rvec_a, dtype=np.float64))[0]
    Rb = cv2.Rodrigues(np.asarray(rvec_b, dtype=np.float64))[0]
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--reference", default=DEFAULT_REF)
    p.add_argument("--detector", default="akaze")
    p.add_argument("--width", type=float, default=WIDTH_M)
    p.add_argument("--save", help="directory to dump the synthetic frames into")
    p.add_argument("--max-trans-err", type=float, default=0.02,
                   help="fraction of the true distance allowed as position error")
    p.add_argument("--max-rot-err", type=float, default=3.0, help="degrees")
    args = p.parse_args()

    ref = load_reference(args.reference)
    t = LogoTracker(ref, args.width, detector=args.detector)
    print("reference: %d x %d px after cropping, %.4f m/px, %d features, logo %.2f x %.2f m"
          % (t.ref_size_px[0], t.ref_size_px[1], t.m_per_px, len(t.ref_kp),
             t.width_m, t.height_m))

    K, D, size = camera()
    # dist, yaw, pitch, what should happen. The refusals are not shortcomings
    # of the code: a 1.3 m plane seen square-on from 6 m does not constrain its
    # own orientation, and the gate is supposed to say so rather than hand back
    # a confident 7 degree error. Looking at it from an angle fixes it, which is
    # the actual mounting advice this table is here to produce.
    cases = [
        (2.0,  0.0,  0.0, "pose"),
        (2.0, 25.0, 10.0, "pose"),
        (2.0, 45.0, 10.0, "pose"),
        (4.0,  0.0,  0.0, "pose"),
        (4.0, 25.0, 10.0, "pose"),
        (4.0, 45.0, 10.0, "pose"),
        (6.0,  0.0,  0.0, "pose"),     # square-on, but upsampling now conditions it
        (6.0, 25.0, 10.0, "pose"),
        (6.0, 45.0, 10.0, "pose"),
        (9.0,  0.0,  0.0, "refuse"),   # square-on at 9 m stays unconstrained
        (9.0, 25.0, 10.0, "pose"),
        (9.0, 45.0, 10.0, "pose"),     # ditto: 2x upsampling rescued this one too
    ]

    failures = 0
    print("\n%-6s %-5s %-5s | %-7s %-7s %-7s %-6s %-7s %s"
          % ("dist", "yaw", "pitch", "err_m", "err_%", "err_deg", "rms", "sigma", "inliers"))
    for dist, yaw, pitch, expect in cases:
        perturb, _ = cv2.Rodrigues(np.array([np.radians(pitch), np.radians(yaw), 0.0]))
        rvec = cv2.Rodrigues(perturb @ face_on())[0]
        tvec = np.array([[0.15], [-0.1], [dist]])
        frame = synthesize(t, K, D, size, rvec, tvec)
        if args.save:
            os.makedirs(args.save, exist_ok=True)
            cv2.imwrite(os.path.join(args.save, "synth_%.0fm_%.0fdeg.png" % (dist, yaw)), frame)
        pose = t.locate(frame, K, D)
        if pose is None:
            ok = (expect == "refuse")
            failures += (not ok)
            print("%-6.1f %-5.0f %-5.0f | %s refused: %s"
                  % (dist, yaw, pitch, "as expected," if ok else "UNEXPECTEDLY,",
                     t.last_reason))
            continue
        if expect == "refuse":
            print("%-6.1f %-5.0f %-5.0f | SHOULD HAVE BEEN REFUSED (sigma %.2f deg)"
                  % (dist, yaw, pitch, pose.rot_sigma_deg))
            failures += 1
            continue
        err = float(np.linalg.norm(pose.tvec.reshape(3) - tvec.reshape(3)))
        rel = err / dist
        derr = rot_error_deg(rvec, pose.rvec)
        bad = rel > args.max_trans_err or derr > args.max_rot_err
        failures += bool(bad)
        print("%-6.1f %-5.0f %-5.0f | %-7.4f %-7.2f %-7.3f %-6.2f %-7.2f %d/%d%s"
              % (dist, yaw, pitch, err, 100 * rel, derr, pose.rms_px,
                 pose.rot_sigma_deg, pose.n_inliers, pose.n_matches,
                 "   <-- OVER LIMIT" if bad else ""))

    # It has to say no when there is nothing there, or every gate above is
    # decoration. Noise, a blank wall, and the logo's own colours scrambled.
    print()
    rng = np.random.RandomState(0)
    negatives = {
        "uniform noise": rng.randint(0, 255, (size[1], size[0]), dtype=np.uint8),
        "blank wall": np.full((size[1], size[0]), 235, dtype=np.uint8),
        "shuffled logo": cv2.resize(
            rng.permutation(cv2.resize(t.ref_gray, (64, 48)).ravel()).reshape(48, 64),
            size, interpolation=cv2.INTER_NEAREST).astype(np.uint8),
    }
    for name, img in negatives.items():
        pose = t.locate(img, K, D)
        ok = pose is None
        failures += (not ok)
        print("negative [%-14s] %s%s" % (name, "rejected: " + t.last_reason if ok
                                         else "ACCEPTED A FALSE POSE", "" if ok else "  <-- BAD"))

    print("\n%s" % ("all checks passed" if failures == 0 else "%d check(s) failed" % failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
