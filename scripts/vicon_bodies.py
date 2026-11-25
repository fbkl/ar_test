#!/usr/bin/env python3
"""Rigid bodies built out of UNLABELLED vicon markers.

Nexus only labels markers that belong to a subject in the model. Anything stuck
on the furniture -- the wall logo, the omron platform -- arrives on
/vicon/markers with an empty marker_name, in arbitrary order, mixed in with
every other stray marker in the volume. There is no identity in the message at
all, only a cloud of anonymous millimetre points.

This module is the missing label. A body is stored as a constellation: the
positions of its markers in its own frame. Finding it again is then a matching
problem -- which k of the n anonymous points have the same pairwise distances
as the template -- and once matched, Kabsch gives the pose. No Nexus model, no
.vsk, nothing to re-fit when the lab changes.

AMBIGUITY, which is the one thing that can bite. Pairwise distances do not
distinguish a constellation from its mirror image, and for a nearly isoceles
triangle they barely distinguish a swap of the two equal sides either. Three
markers around the omron AR marker measure 169.5 / 167.3 / 236.4 mm: the two
legs differ by 2.2 mm, so any tolerance loose enough for real vicon noise
admits BOTH assignments, and they differ by a 180 degree flip. So the matcher
does not trust distances alone -- it scores every consistent assignment by its
Kabsch residual and, when two are too close to call, takes the one nearest the
pose it saw last (or the surveyed reference on the first frame). That is a
continuity assumption, and it is stated here rather than hidden: a body that
teleports while unobserved can come back flipped.

The cure is geometric, not algorithmic: move one marker two centimetres so the
triangle is properly scalene, and re-survey. `check_ambiguity` below says which
bodies need it.

No ROS in this file, so test_vicon_bodies.py can beat on it without a master.
"""
import os
import numpy as np

__all__ = ["Body", "kabsch", "match_template", "fit_body", "check_ambiguity",
           "separation",
           "load_body", "load_bodies", "dump_body", "quat_xyzw", "mat_from_quat",
           "pose_difference"]


# --------------------------------------------------------------------------
# geometry
# --------------------------------------------------------------------------

def _pdist(P):
    d = P[:, None, :] - P[None, :, :]
    return np.sqrt((d * d).sum(-1))


def kabsch(A, B):
    """Rigid A->B, no scale. Returns R, t with B ~= R @ A.T + t.

    Deliberately NOT umeyama: survey_logo.py fits a scale because it is mapping
    pixels onto millimetres, but here both sides are vicon metres and a free
    scale would silently absorb a bad correspondence into a 2% size change
    instead of showing up as the residual it is.
    """
    A = np.asarray(A, float)
    B = np.asarray(B, float)
    muA, muB = A.mean(0), B.mean(0)
    H = (A - muA).T @ (B - muB)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, muB - R @ muA


def match_template(P, T, tol):
    """Which of the candidate points P are the template points T.

    Yields (idx, dist_rms) for every assignment consistent to within `tol`,
    where idx[i] is the index into P of template point i. Backtracking: a
    candidate may only take template slot i if its distance to every slot
    already filled matches the template's to within tol, so a wrong first guess
    dies on the second point rather than after a full permutation.
    """
    P = np.asarray(P, float)
    T = np.asarray(T, float)
    n, k = len(P), len(T)
    if n < k or k < 3:
        return
    DT, DP = _pdist(T), _pdist(P)

    # Fill the longest template edge first: it is the most selective constraint
    # available, so the search prunes at depth 2 instead of depth k.
    i0, j0 = np.unravel_index(np.argmax(DT), DT.shape)
    order = [int(i0), int(j0)] + [i for i in range(k) if i not in (i0, j0)]

    assign = {}

    def rec(depth):
        if depth == k:
            idx = [assign[i] for i in range(k)]
            err = DP[np.ix_(idx, idx)] - DT
            yield idx, float(np.sqrt((err ** 2).sum() / (k * (k - 1))))
            return
        slot = order[depth]
        used = set(assign.values())
        for c in range(n):
            if c in used:
                continue
            if all(abs(DP[c, assign[s]] - DT[slot, s]) <= tol for s in assign):
                assign[slot] = c
                for hit in rec(depth + 1):
                    yield hit
                del assign[slot]

    for hit in rec(0):
        yield hit


def fit_body(P, T, tol, prior=None, ambiguous_factor=2.0):
    """Locate template T in the point cloud P.

    Returns a dict with R, t, idx, rms (metres), n_candidates and ambiguous,
    or None if nothing matched. `prior` is (R, t) of where the body was last
    seen; when two assignments fit about equally well (within
    `ambiguous_factor` in residual) it decides between them, because distances
    alone cannot -- see the module docstring.
    """
    P = np.asarray(P, float)
    fits = []
    for idx, _ in match_template(P, T, tol):
        R, t = kabsch(T, P[idx])
        res = np.linalg.norm(P[idx] - (T @ R.T + t), axis=1)
        fits.append(dict(R=R, t=t, idx=idx, rms=float(np.sqrt((res ** 2).mean())),
                         residuals=res))
    if not fits:
        return None
    fits.sort(key=lambda f: f["rms"])
    ambiguous = (len(fits) > 1
                 and fits[1]["rms"] <= ambiguous_factor * max(fits[0]["rms"], 1e-6))
    best = fits[0]
    if ambiguous and prior is not None:
        pr, pt = prior
        best = min(fits, key=lambda f: sum(pose_difference(f["R"], f["t"], pr, pt)))
    best["ambiguous"] = bool(ambiguous)
    best["n_fits"] = len(fits)
    return best


def pose_difference(R1, t1, R2, t2):
    """(metres, radians) between two poses."""
    dt = float(np.linalg.norm(np.asarray(t1) - np.asarray(t2)))
    c = (np.trace(np.asarray(R1) @ np.asarray(R2).T) - 1.0) / 2.0
    return dt, float(np.arccos(np.clip(c, -1.0, 1.0)))


def check_ambiguity(T, tol):
    """How badly a constellation's own symmetry confuses the matcher.

    Matches the template against itself and reports every assignment other than
    the identity that survives `tol`. Zero is what you want. Anything else means
    this body can come back flipped, and the fix is to move a marker, not to
    tune the tolerance.
    """
    T = np.asarray(T, float)
    bad = []
    for idx, rms in match_template(T, T, tol):
        if list(idx) != list(range(len(T))):
            bad.append((list(idx), rms))
    return bad


def separation(T):
    """How much slack a constellation can take before it stops naming itself.

    The smallest distance-matrix perturbation under which some assignment other
    than the identity becomes consistent -- i.e. the largest pairwise error the
    matcher could see before the body might come back permuted. A tolerance of
    half this is safe; the surveyed omron triangle gives 2.15 mm, so 4 mm of
    slack was already past the point of no return and 1 mm is fine.

    Exhaustive over permutations, which is k! and therefore only sane for the
    handful of markers these bodies carry. inf for a perfectly scalene set of
    one, and for k < 2.
    """
    import itertools
    T = np.asarray(T, float)
    k = len(T)
    D = _pdist(T)
    best = np.inf
    for perm in itertools.permutations(range(k)):
        if list(perm) == list(range(k)):
            continue
        best = min(best, float(np.abs(D[np.ix_(perm, perm)] - D).max()))
    return best


def quat_xyzw(R):
    """Rotation matrix -> (x, y, z, w). Branches, so it survives trace ~ -1."""
    R = np.asarray(R, float)
    tr = R.trace()
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
             (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s,
             (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s,
             (R[0, 2] - R[2, 0]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s,
             (R[1, 0] - R[0, 1]) / s]
    q = np.array(q, float)
    return q / np.linalg.norm(q)


def mat_from_quat(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# --------------------------------------------------------------------------
# storage
# --------------------------------------------------------------------------

class Body(object):
    """One surveyed constellation. Metres throughout; vicon's millimetres are
    converted at the ROS boundary and never make it in here."""

    def __init__(self, name, markers_m, parent="room", frame=None,
                 reference=None, tol_m=0.004, min_markers=None, note="",
                 surveyed="", room_in_map=(0.0, 0.0, 0.0)):
        self.name = name
        # Vicon reports millimetres in its own world frame; everything here is
        # metres in `room`. This is where that offset lives, in the body file
        # rather than in a launch parameter, because a template surveyed in one
        # frame and matched in another fits perfectly and lands a metre out --
        # which is exactly what happened the first time.
        self.room_in_map = np.asarray(room_in_map, float).reshape(3)
        self.frame = frame or name
        self.parent = parent
        self.markers = np.asarray(markers_m, float).reshape(-1, 3)
        self.reference = reference          # (R, t) or None
        self.tol_m = float(tol_m)
        self.min_markers = int(min_markers or len(self.markers))
        self.note = note
        self.surveyed = surveyed

    def __repr__(self):
        return "<Body %s: %d markers, tol %.1f mm>" % (
            self.name, len(self.markers), 1000 * self.tol_m)


def load_body(path):
    import yaml
    with open(path) as f:
        d = yaml.safe_load(f)
    ref = None
    if d.get("reference"):
        ref = (mat_from_quat(d["reference"]["rotation_xyzw"]),
               np.asarray(d["reference"]["translation"], float))
    m = d.get("match", {}) or {}
    return Body(d["name"], d["markers_m"], parent=d.get("parent", "room"),
                frame=d.get("frame"), reference=ref,
                tol_m=m.get("tol_m", 0.004), min_markers=m.get("min_markers"),
                note=d.get("note", ""), surveyed=d.get("surveyed", ""),
                room_in_map=d.get("room_in_map", [0.0, 0.0, 0.0]))


def load_bodies(paths):
    """Load body files. A directory means every *.yaml in it."""
    out = []
    for p in ([paths] if isinstance(paths, str) else list(paths)):
        if os.path.isdir(p):
            out += [load_body(os.path.join(p, f))
                    for f in sorted(os.listdir(p)) if f.endswith((".yaml", ".yml"))]
        else:
            out.append(load_body(p))
    return out


def dump_body(body, header=""):
    """One body as YAML text. One file per body on purpose: the survey tool
    rewrites a whole file every time it runs, and clobbering one body's notes
    is annoying where clobbering every body's notes is a bug report."""
    L = []
    if header:
        L += ["# " + ln if ln else "#" for ln in header.rstrip().split("\n")]
        L.append("")
    L.append("name: %s" % body.name)
    L.append("frame: %s" % body.frame)
    L.append("parent: %s" % body.parent)
    L.append("# Where `parent` sits in vicon's own world frame, metres. The node")
    L.append("# subtracts this from every marker before matching, so this file and")
    L.append("# the node cannot disagree about which frame the template is in.")
    L.append("room_in_map: [%.6f, %.6f, %.6f]" % tuple(body.room_in_map))
    if body.surveyed:
        L.append("surveyed: \"%s\"" % body.surveyed)
    L.append("")
    L.append("# Marker positions in the BODY frame, metres. Order matters only")
    L.append("# in that it has to stay the same as `reference`.")
    L.append("markers_m:")
    for p in body.markers:
        L.append("  - [%12.6f, %12.6f, %12.6f]" % tuple(p))
    L.append("")
    if body.reference is not None:
        R, t = body.reference
        q = quat_xyzw(R)
        L.append("# Where the body sat when it was surveyed -- the 'typical' pose.")
        L.append("# The matcher uses it to break ties on the first frame, and")
        L.append("# tf_compare.py uses it to say how far the thing has since moved.")
        L.append("reference:")
        L.append("  translation: [%.6f, %.6f, %.6f]" % tuple(t))
        L.append("  rotation_xyzw: [%.6f, %.6f, %.6f, %.6f]" % tuple(q))
        L.append("")
    L.append("match:")
    L.append("  tol_m: %.4f        # pairwise distance slack; vicon sd is ~0.4 mm" % body.tol_m)
    L.append("  min_markers: %d" % body.min_markers)
    if body.note:
        L.append("")
        L.append("note: >")
        for ln in body.note.rstrip().split("\n"):
            L.append("  " + ln)
    return "\n".join(L) + "\n"
