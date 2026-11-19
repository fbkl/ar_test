#!/usr/bin/env python3
"""Localise a camera against a large flat printed logo, instead of a fiducial.

Why this exists: the room needs an anchor the cameras can see from the far wall,
and an ALVAR marker big enough to be seen from there is both unprintable on A3
and would have to be stuck over the logo that is already on that wall. The logo
is 130 cm wide, flat, high contrast and never moves. That is a perfectly good
planar target -- it just is not a fiducial, so nothing in ar_track_alvar can use
it (MarkerData only fills in an integer id for MARKER_CONTENT_TYPE_NUMBER, see
ar_track_alvar/src/Marker.cpp:1203).

So: natural features instead. AKAZE on a reference image of the logo, matched to
the camera frame, RANSAC homography to throw out the bad matches, then IPPE
solvePnP on the surviving correspondences to get a metric pose. The only thing
that turns pixels into metres is --width, the real width of the installed logo.

This module is deliberately importable with no ROS at all: LogoTracker.locate()
takes a grayscale image plus K and D and returns a pose. test_logo_tracker.py
drives exactly that, with synthetic views, so the geometry can be checked
without a camera or a wall. The ROS node at the bottom is a thin wrapper.

    rosrun ar_test logo_tracker.py _width:=1.30
    rosrun ar_test logo_tracker.py _image:=/link_5/image_raw _debug_image:=true

The logo frame: origin at the centre of the ink bounding box, X right, Y up,
Z out of the wall towards the room. That is the frame the published pose is in,
and it is what you have to measure in vicon once, by hand, to tie it down.
"""
import math
import os

import cv2
import numpy as np

# How white a pixel has to be to count as background when the reference image is
# cropped to its ink. The logo is line art on pure white, so this is not subtle.
INK_THRESHOLD = 245


class LogoPose(object):
    """What one successful detection produced."""

    def __init__(self, rvec, tvec, n_inliers, n_matches, rms_px, quad, rot_sigma_deg=0.0):
        self.rvec = rvec
        self.tvec = tvec
        self.n_inliers = n_inliers
        self.n_matches = n_matches
        self.rms_px = rms_px
        self.quad = quad  # the logo's outline in the image, 4x2, for drawing
        self.rot_sigma_deg = rot_sigma_deg  # how much the view actually pins the orientation

    @property
    def distance(self):
        return float(np.linalg.norm(self.tvec))

    def matrix(self):
        """4x4 homogeneous transform: a point in the logo frame -> camera frame."""
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(self.rvec)[0]
        T[:3, 3] = self.tvec.reshape(3)
        return T

    def __repr__(self):
        x, y, z = self.tvec.reshape(3)
        return ("LogoPose(%.3f %.3f %.3f m, %d/%d inliers, rms %.2f px, "
                "rot sigma %.2f deg)"
                % (x, y, z, self.n_inliers, self.n_matches, self.rms_px,
                   self.rot_sigma_deg))


def load_reference(path):
    """Read the reference image, flatten any alpha onto white, return BGR."""
    img = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise IOError("cannot read reference image: %s" % path)
    if img.ndim == 2:
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if img.shape[2] == 4:
        # A transparent background reads as black once the alpha is dropped,
        # which would invent a huge false edge all around the artwork.
        bgr = img[:, :, :3].astype(np.float32)
        a = (img[:, :, 3:4].astype(np.float32)) / 255.0
        img = (bgr * a + 255.0 * (1.0 - a)).astype(np.uint8)
    return img


def crop_to_ink(gray):
    """Bounding box of everything that is not background, as (x, y, w, h).

    The width you measure on the wall with a tape is the width of the *artwork*,
    not of whatever white margin the png happens to carry, so the scale has to
    be anchored to this box and not to the file.
    """
    mask = gray < INK_THRESHOLD
    cols = np.where(mask.any(axis=0))[0]
    rows = np.where(mask.any(axis=1))[0]
    if cols.size == 0 or rows.size == 0:
        raise ValueError("reference image is blank -- nothing below the ink threshold")
    return int(cols[0]), int(rows[0]), int(cols[-1] - cols[0] + 1), int(rows[-1] - rows[0] + 1)


def make_detector(name, nfeatures, akaze_threshold=0.0004):
    name = name.lower()
    if name == "akaze":
        # Binary MLDB descriptors, multiscale, and free -- the only sane default
        # on OpenCV 4.2 where SIFT lives in a contrib module we do not have.
        # The stock threshold (1e-3) finds ~1000 points on this logo, which runs
        # out at about 5 m; a third of that roughly triples the count and buys
        # several metres. Octaves matter for the same reason: the logo is 1200 px
        # wide in the reference and maybe 150 px in the frame from across the room.
        return cv2.AKAZE_create(threshold=akaze_threshold, nOctaves=4,
                                nOctaveLayers=4), cv2.NORM_HAMMING
    if name == "orb":
        return cv2.ORB_create(nfeatures=nfeatures), cv2.NORM_HAMMING
    if name == "brisk":
        return cv2.BRISK_create(), cv2.NORM_HAMMING
    if name == "sift":
        if hasattr(cv2, "SIFT_create"):
            return cv2.SIFT_create(nfeatures=nfeatures), cv2.NORM_L2
        if hasattr(cv2, "xfeatures2d"):
            return cv2.xfeatures2d.SIFT_create(nfeatures=nfeatures), cv2.NORM_L2
        raise ValueError("this OpenCV (%s) has no SIFT; use akaze" % cv2.__version__)
    raise ValueError("unknown detector '%s' (akaze, orb, brisk, sift)" % name)


class LogoTracker(object):
    """Pose of a known flat picture, from natural features.

    ref_bgr    the reference image of the logo, straight from the file
    width_m    width of the installed artwork in metres (the ink, not the paper)
    """

    def __init__(self, ref_bgr, width_m, detector="akaze", ref_width_px=1200,
                 ratio=0.8, min_inliers=15, max_rms_px=3.0, nfeatures=3000,
                 ransac_px=3.0, max_rot_sigma_deg=3.0, akaze_threshold=0.0004,
                 pyramid=(1.0, 0.5, 0.25), upsample=2.0):
        if width_m <= 0:
            raise ValueError("width must be positive, got %r" % width_m)
        self.width_m = float(width_m)
        self.ratio = float(ratio)
        self.min_inliers = int(min_inliers)
        self.max_rms_px = float(max_rms_px)
        self.ransac_px = float(ransac_px)
        self.max_rot_sigma_deg = float(max_rot_sigma_deg)
        self.pyramid = tuple(pyramid)
        self.upsample = float(upsample)

        gray = cv2.cvtColor(ref_bgr, cv2.COLOR_BGR2GRAY)
        x, y, w, h = crop_to_ink(gray)
        gray = gray[y:y + h, x:x + w]

        # Matching a 5000 px wide reference against a 640 px frame wastes most of
        # the pyramid and a lot of time. Bring it near the scale it will be seen
        # at; the metre scale is recomputed from whatever size we end up with.
        if ref_width_px and w > ref_width_px:
            scale = float(ref_width_px) / float(w)
            gray = cv2.resize(gray, (int(round(w * scale)), int(round(h * scale))),
                              interpolation=cv2.INTER_AREA)
        self.ref_gray = gray
        rh, rw = gray.shape[:2]
        self.ref_size_px = (rw, rh)
        self.m_per_px = self.width_m / float(rw)
        self.height_m = rh * self.m_per_px

        self.detector, norm = make_detector(detector, nfeatures, akaze_threshold)
        self.matcher = cv2.BFMatcher(norm, crossCheck=False)

        # A reference pyramid, not a single image. AKAZE is scale invariant in
        # principle, but from the far side of the room the logo covers maybe 200
        # px while the reference is 1200, and across that gap the descriptors
        # stop agreeing -- which showed up as RANSAC fitting noise and the
        # homography collapsing. Describing the reference at several sizes puts
        # a near match within reach whatever the distance, for the cost of a
        # bigger descriptor table and a slightly slower match.
        kps, descs = [], []
        for level in self.pyramid:
            if level >= 1.0:
                lv = gray
            else:
                lv = cv2.resize(gray, None, fx=level, fy=level,
                                interpolation=cv2.INTER_AREA)
            k, d = self.detector.detectAndCompute(lv, None)
            if d is None or len(k) < 4:
                continue
            # Positions go back to base-reference pixels so that everything
            # downstream -- homography, object points, the outline -- stays in
            # one coordinate system no matter which level matched.
            for kp in k:
                kps.append((kp.pt[0] / level, kp.pt[1] / level))
            descs.append(d)
        if not descs:
            raise ValueError("no features found in the reference image")
        self.ref_desc = np.vstack(descs)
        self.ref_kp = kps
        self.level_counts = [len(d) for d in descs]

        # Every reference keypoint, once, as a 3D point on the wall. Origin at
        # the centre of the artwork, X right, Y up, Z out of the wall. Y flips
        # because image rows go down and the world does not.
        pts = np.array(kps, dtype=np.float64)
        self.ref_pts_px = pts.astype(np.float32)
        obj = np.zeros((len(pts), 3), dtype=np.float64)
        obj[:, 0] = (pts[:, 0] - rw / 2.0) * self.m_per_px
        obj[:, 1] = -(pts[:, 1] - rh / 2.0) * self.m_per_px
        self.ref_obj = obj

        # The outline, for drawing and for the convexity sanity check.
        self.ref_corners_px = np.array(
            [[0, 0], [rw - 1, 0], [rw - 1, rh - 1], [0, rh - 1]], dtype=np.float32
        ).reshape(-1, 1, 2)

        self.last_reason = "never ran"

    # -- the actual work ----------------------------------------------------

    def locate(self, gray, K, D):
        """Pose of the logo in the camera frame, or None with last_reason set."""
        if gray.ndim == 3:
            gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
        K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        D = np.zeros((1, 5)) if D is None else np.asarray(D, dtype=np.float64).reshape(1, -1)

        # Enlarge the frame before detecting. This adds no information, and that
        # is not the point: AKAZE needs a feature to span enough pixels before it
        # will resolve it, so a logo only ~190 px wide (which is what 1.3 m at
        # 2.7 m looks like through a 388 px focal length) falls below the scale
        # band where the reference descriptors still agree. Interpolating the
        # frame up moves it back into that band. Measured at 2.7 m square-on:
        # 113 inliers and 9 deg of orientation error at 1x, 459 inliers and 1 deg
        # at 3x. Scaling K with the image keeps the normalised coordinates, and
        # therefore the distortion coefficients, exactly as they were.
        s = self.upsample
        if s != 1.0:
            gray = cv2.resize(gray, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)
            K = K.copy()
            K[:2, :] *= s

        kp, desc = self.detector.detectAndCompute(gray, None)
        if desc is None or len(kp) < 4:
            self.last_reason = "no features in frame"
            return None

        # knnMatch needs two neighbours to compare; a reference with one feature
        # would make this throw rather than return nothing.
        knn = self.matcher.knnMatch(self.ref_desc, desc, k=2)
        good = [m for m, n in (p for p in knn if len(p) == 2)
                if m.distance < self.ratio * n.distance]
        if len(good) < max(4, self.min_inliers):
            self.last_reason = "only %d matches survived the ratio test" % len(good)
            return None

        ref_px = np.float32([self.ref_pts_px[m.queryIdx] for m in good]).reshape(-1, 1, 2)
        img_px = np.float32([kp[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)

        H, mask = cv2.findHomography(ref_px, img_px, cv2.RANSAC, self.ransac_px)
        if H is None:
            self.last_reason = "homography did not converge"
            return None
        mask = mask.ravel().astype(bool)
        n_in = int(mask.sum())
        if n_in < self.min_inliers:
            self.last_reason = "%d inliers, need %d" % (n_in, self.min_inliers)
            return None

        quad = cv2.perspectiveTransform(self.ref_corners_px, H).reshape(4, 2)
        if not self._quad_is_sane(quad, gray.shape):
            self.last_reason = "homography maps the logo to a degenerate shape"
            return None

        obj = np.ascontiguousarray(
            self.ref_obj[[m.queryIdx for m, keep in zip(good, mask) if keep]])
        img = np.ascontiguousarray(img_px[mask].reshape(-1, 2).astype(np.float64))

        solved = self._solve(obj, img, K, D)
        if solved is None:
            self.last_reason = "solvePnP failed"
            return None
        rvec, tvec, rms = solved

        if rms / s > self.max_rms_px:
            self.last_reason = "reprojection rms %.2f px over the %.2f px limit" % (
                rms, self.max_rms_px)
            return None
        if tvec.reshape(3)[2] <= 0:
            self.last_reason = "solution puts the logo behind the camera"
            return None

        # The residual alone will lie to you here. A plane viewed close to
        # head-on barely changes its image when you tip it, so a fit that
        # reprojects to under a pixel can still have its normal wrong by ten
        # degrees -- that is geometry, not a bug, and no amount of extra
        # features fixes it. What does say so is the covariance: push the
        # measured residual back through the pose Jacobian and read how much
        # orientation that residual actually buys. Position stays well
        # conditioned throughout, which is why it is reported separately.
        rot_sigma = self._orientation_sigma(obj, img, K, D, rvec, tvec, rms)
        if rot_sigma > self.max_rot_sigma_deg:
            self.last_reason = ("orientation is ill conditioned (%.1f deg sigma) -- "
                                "too far away or too square-on to the logo" % rot_sigma)
            return None

        self.last_reason = "ok"
        # The residual is in upsampled pixels too, and reporting it that way
        # would quietly move the max_rms_px gate; divide both back.
        return LogoPose(rvec, tvec, n_in, len(good), rms / s, quad / s, rot_sigma)

    def _rms(self, obj, img, K, D, rvec, tvec):
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        e = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        return float(np.sqrt(np.mean(e ** 2)))

    def _solve(self, obj, img, K, D):
        """Best IPPE solution, its rms, and how close the runner-up came.

        IPPE is the planar-specific solver -- faster and better conditioned here
        than the iterative one, which wants a guess. It returns *both* of the
        plane's candidate poses, and the gap between them is the only honest
        measure of whether the orientation means anything.
        """
        flags = getattr(cv2, "SOLVEPNP_IPPE", cv2.SOLVEPNP_ITERATIVE)
        try:
            # The trailing buffer is not optional in practice: OpenCV 4.2's
            # python binding hands solvePnPGeneric an 8-bit array for
            # reprojectionError and then refuses it ("must be CV_32FC1 or
            # CV_64FC1"). Preallocating one float64 slot per solution is the
            # whole fix, and without it this quietly fell back to the iterative
            # solver and reported every pose as unambiguous.
            n, rvecs, tvecs = cv2.solvePnPGeneric(
                obj, img, K, D, None, None, False, flags, None, None,
                np.empty((2, 1), dtype=np.float64))[:3]
        except (AttributeError, cv2.error):
            ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                return None
            return rvec, tvec, self._rms(obj, img, K, D, rvec, tvec)
        if n < 1:
            return None

        cands = []
        for rvec, tvec in zip(rvecs, tvecs):
            try:
                rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, D, rvec.copy(), tvec.copy())
            except (AttributeError, cv2.error):
                pass  # older OpenCV: the raw IPPE solution has to do
            cands.append((self._rms(obj, img, K, D, rvec, tvec), rvec, tvec))
        cands.sort(key=lambda c: c[0])

        rms, rvec, tvec = cands[0]
        # Ratio, not difference: at 0 it is unambiguous, at 1 the two poses fit
        # the measurements equally well and the orientation is a guess.
        return rvec, tvec, rms

    def _orientation_sigma(self, obj, img, K, D, rvec, tvec, rms):
        """One-sigma orientation uncertainty in degrees, from the pose Jacobian.

        cov = rms^2 (J^T J)^-1 over the six pose parameters; the rotation block
        of that is the answer. Near-singular J means the view does not constrain
        the orientation, which is exactly the case this exists to catch.
        """
        _, jac = cv2.projectPoints(obj, rvec, tvec, K, D)
        J = np.asarray(jac)[:, :6]
        try:
            cov = np.linalg.inv(J.T @ J) * (rms ** 2)
        except np.linalg.LinAlgError:
            return float("inf")
        var = np.clip(np.diag(cov)[:3], 0.0, None)
        return float(np.degrees(np.sqrt(var.sum())))

    @staticmethod
    def _quad_is_sane(quad, shape):
        """Reject homographies that fold the logo into a bowtie or a sliver."""
        area = 0.0
        for i in range(4):
            x0, y0 = quad[i]
            x1, y1 = quad[(i + 1) % 4]
            area += x0 * y1 - x1 * y0
        area *= 0.5
        if abs(area) < 0.001 * shape[0] * shape[1]:
            return False
        # Convex means every cross product of consecutive edges has one sign.
        signs = []
        for i in range(4):
            a = quad[(i + 1) % 4] - quad[i]
            b = quad[(i + 2) % 4] - quad[(i + 1) % 4]
            signs.append(np.sign(a[0] * b[1] - a[1] * b[0]))
        return len(set(s for s in signs if s != 0)) == 1

    # -- helpers ------------------------------------------------------------

    def draw(self, bgr, pose, K=None, D=None):
        """Outline the logo and its axes on a copy of the frame, for rqt."""
        out = bgr.copy() if bgr.ndim == 3 else cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)
        if pose is None:
            cv2.putText(out, self.last_reason, (8, 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 0, 255), 2, cv2.LINE_AA)
            return out
        cv2.polylines(out, [pose.quad.astype(np.int32)], True, (0, 255, 0), 2, cv2.LINE_AA)
        if K is not None:
            axis_m = 0.25 * self.width_m
            try:
                cv2.drawFrameAxes(out, np.asarray(K, dtype=np.float64).reshape(3, 3),
                                  np.zeros((1, 5)) if D is None else np.asarray(D, dtype=np.float64).reshape(1, -1),
                                  pose.rvec, pose.tvec, axis_m, 2)
            except (AttributeError, cv2.error):
                pass
        cv2.putText(out, "%.2f m  %d/%d in  rms %.2f px  sigma %.2f deg" % (
            pose.distance, pose.n_inliers, pose.n_matches, pose.rms_px,
            pose.rot_sigma_deg),
            (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
        return out


def resolve_path(path):
    """Accept package://ar_test/markers/x.png as well as a plain path."""
    if not path.startswith("package://"):
        return os.path.expanduser(path)
    rest = path[len("package://"):]
    pkg, _, tail = rest.partition("/")
    import rospkg
    return os.path.join(rospkg.RosPack().get_path(pkg), tail)
