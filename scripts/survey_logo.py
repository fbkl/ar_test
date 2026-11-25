#!/usr/bin/env python3
"""Survey the wall logo into the vicon/room frame, and fix its metric scale.

Stick three retroreflective markers on the artwork, mark where you put them on
a copy of the reference PNG with red dots, and run this. It reads the unlabelled
markers off /vicon/markers, matches them to the dots by their pairwise distances,
and fits a similarity transform from the reference image onto vicon. That one fit
gives BOTH the logo's pose in the room and its true size, so the size never has to
be tape-measured again.

Mask everything else first -- a blanket over the robot is enough. Any other
unlabelled marker in the volume will be picked up as a fourth point and refused.

  rosrun ar_test survey_logo.py --annotated ~/Pictures/hvl_logo_dots.png

Why a similarity fit and not a tape: a tape across an artwork with no square
corner has ambiguous endpoints (a 10% spread, measured), while vicon reads the
same span to better than a millimetre. What is left is how accurately the markers
were stuck on the landmarks you drew, which the residuals report directly.
"""
import argparse, itertools, os, sys
import numpy as np

REF_INK = dict(x0=78, y0=292, w=4772, h=2987)   # ink bbox of hvl_robotics_logo.png


def red_dots(path, min_area=30):
    import cv2
    im = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if im is None:
        sys.exit("cannot read %s" % path)
    if im.shape[2] == 4:
        a = (im[:, :, 3] / 255.0)[..., None]
        im = (im[:, :, :3].astype(float) * a + 255 * (1 - a)).astype(np.uint8)
    b, g, r = [im[:, :, i].astype(int) for i in range(3)]
    mask = ((r > 110) & (r - g > 55) & (r - b > 55)).astype(np.uint8)
    n, _, st, ct = cv2.connectedComponentsWithStats(mask, 8)
    pts = [ct[i] for i in range(1, n) if st[i, cv2.CC_STAT_AREA] >= min_area]
    return np.array(sorted(pts, key=lambda p: p[0]))


def collect_markers(topic, n_frames, timeout):
    import rospy
    from vicon_bridge.msg import Markers
    acc = []

    def cb(m):
        if len(acc) < n_frames:
            acc.append([(k.translation.x, k.translation.y, k.translation.z)
                        for k in m.markers if not k.marker_name and not k.occluded])

    rospy.init_node("survey_logo", anonymous=True)
    rospy.Subscriber(topic, Markers, cb, queue_size=20)
    t0 = rospy.get_time()
    while not rospy.is_shutdown() and len(acc) < n_frames and rospy.get_time() - t0 < timeout:
        rospy.sleep(0.05)
    if not acc:
        sys.exit("no frames on %s -- is Nexus in Live mode? (see doc)" % topic)

    counts = sorted(set(len(u) for u in acc))
    print("%d frames, unlabelled markers per frame: %s" % (len(acc), counts))
    flat = np.array([p for u in acc for p in u])
    groups = {}
    for p in flat:
        groups.setdefault(tuple(np.round(np.array(p) / 20.0).astype(int)), []).append(p)
    stable = [(len(v), np.mean(v, 0), np.std(v, 0)) for v in groups.values()
              if len(v) > 0.3 * len(acc)]
    stable.sort(key=lambda c: -c[0])
    for c, mu, sd in stable:
        print("  n=%4d  (%9.2f, %9.2f, %9.2f) mm   sd (%.2f, %.2f, %.2f)"
              % (c, mu[0], mu[1], mu[2], sd[0], sd[1], sd[2]))
    return np.array([mu for _, mu, _ in stable])


def match(dots, V):
    """Pick the dot->marker permutation whose pairwise distance ratios agree."""
    pairs = [(i, j) for i in range(len(dots)) for j in range(i + 1, len(dots))]
    best = None
    for perm in itertools.permutations(range(len(V))):
        ratios = [np.linalg.norm(dots[i] - dots[j]) / np.linalg.norm(V[perm[i]] - V[perm[j]])
                  for i, j in pairs]
        spread = max(ratios) / min(ratios)
        if best is None or spread < best[0]:
            best = (spread, perm, ratios)
    return best


def umeyama(A, B):
    """Similarity A->B. Returns scale, R, t with B ~= s*R@A + t."""
    muA, muB = A.mean(0), B.mean(0)
    Ac, Bc = A - muA, B - muB
    U, S, Vt = np.linalg.svd(Ac.T @ Bc / len(A))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    s = float((S * np.diag(D)).sum() / ((Ac ** 2).sum() / len(A)))
    return s, R, muB - s * R @ muA


def quat_xyzw(R):
    w = np.sqrt(max(0.0, 1 + R.trace())) / 2
    return np.array([(R[2, 1] - R[1, 2]) / (4 * w),
                     (R[0, 2] - R[2, 0]) / (4 * w),
                     (R[1, 0] - R[0, 1]) / (4 * w), w])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--annotated", required=True, help="reference PNG with red dots")
    ap.add_argument("--topic", default="/vicon/markers")
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--room-in-map", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    help="where the room frame sits in the vicon/map frame")
    ap.add_argument("--standoff", type=float, default=0.0,
                    help="marker centre height above the vinyl, metres; the ink "
                         "plane is this far behind the fitted marker plane")
    ap.add_argument("--out", default=None, help="write YAML here")
    args = ap.parse_args()

    dots = red_dots(args.annotated)
    print("found %d red dots:" % len(dots))
    for d in dots:
        print("  (%.1f, %.1f) px" % (d[0], d[1]))
    V = collect_markers(args.topic, args.frames, args.timeout)
    if len(V) != len(dots):
        sys.exit("%d dots but %d stable markers -- mask the rest of the volume"
                 % (len(dots), len(V)))

    spread, perm, ratios = match(dots, V)
    print("\ncorrespondence %s, px/mm ratio spread %.4f" % (perm, spread))
    print("  pairwise px/mm: %s" % ", ".join("%.4f" % r for r in ratios))
    if spread > 1.05:
        print("  WARNING: >5%% spread. The markers are not where the dots say.")
    Vp = V[list(perm)]

    ink = REF_INK
    A = np.array([[d[0] - ink["x0"] - ink["w"] / 2.0,
                   -(d[1] - ink["y0"] - ink["h"] / 2.0), 0.0] for d in dots])
    s, R, t = umeyama(A, Vp)                       # A in px, Vp in mm -> s is mm/px
    res = np.linalg.norm(Vp - (s * (R @ A.T).T + t), axis=1)
    mpp = s / 1000.0
    t_map = t / 1000.0 - args.standoff * R[:, 2]
    t_room = t_map - np.array(args.room_in_map)
    q = quat_xyzw(R)

    print("\nscale      %.6f mm/px" % s)
    print("ink        %.4f x %.4f m" % (ink["w"] * mpp, ink["h"] * mpp))
    print("residuals  %s mm" % np.round(res, 2).tolist())
    print("\nunconstrained sanity checks:")
    print("  Y_logo off plumb          %.2f deg"
          % np.degrees(np.arccos(abs(np.dot(R[:, 1], [0, 0, 1])))))
    print("  roll about the normal     %.2f deg"
          % np.degrees(np.arctan2(np.dot(R[:, 0], [0, 0, 1]), np.linalg.norm(R[:2, 0]))))
    print("  wall normal in vicon      %s" % np.round(R[:, 2], 4).tolist())
    print("  centre above the floor    %.4f m" % t_map[2])
    print("\nroom -> hvl_logo")
    print("  translation %.5f %.5f %.5f" % tuple(t_room))
    print("  rotation    %.6f %.6f %.6f %.6f" % tuple(q))
    print("\n  <node pkg=\"tf2_ros\" type=\"static_transform_publisher\" name=\"hvl_logo_tf\"")
    print("        args=\"%.5f %.5f %.5f %.6f %.6f %.6f %.6f room hvl_logo\" />"
          % (t_room[0], t_room[1], t_room[2], q[0], q[1], q[2], q[3]))

    if args.out:
        with open(args.out, "w") as f:
            f.write("hvl_logo:\n")
            f.write("  m_per_px: %.9f\n" % mpp)
            f.write("  width: %.4f\n  height: %.4f\n" % (ink["w"] * mpp, ink["h"] * mpp))
            f.write("  parent: room\n  child: hvl_logo\n")
            f.write("  translation: [%.5f, %.5f, %.5f]\n" % tuple(t_room))
            f.write("  rotation_xyzw: [%.6f, %.6f, %.6f, %.6f]\n" % tuple(q))
            f.write("  marker_standoff: %.4f\n" % args.standoff)
            f.write("  residuals_mm: %s\n" % np.round(res, 2).tolist())
        print("\nwrote %s" % args.out)


if __name__ == "__main__":
    main()
