#!/usr/bin/env python3
"""Two frames that ought to be the same thing: by how much are they not.

Looks up a -> b in tf. If a and b really are the same physical object reached
by two different routes, that transform is the identity and whatever it is
instead is the error of the longer route. Publishes the distance, the angle and
the residual transform itself, and prints a mean +- sd every so often so there
is a number to quote rather than an impression.

    roslaunch ar_test vicon_vs_vision.launch

    rosrun ar_test tf_compare.py _a:=hvl_logo_vicon _b:=hvl_logo

Per pair <name>:
    ~<name>/error   Vector3 (millimetres, degrees, age of the older lookup, s)
    ~<name>/delta   TransformStamped, a -> b, for when the direction matters

READ THIS BEFORE QUOTING A NUMBER OUT OF IT. What the comparison measures
depends entirely on which two routes you picked, and three of them are worth
having clear:

  hvl_logo_vicon vs hvl_logo
      Live vicon against the static transform surveyed on 2026-11-19. Both
      sides are vicon, so this is NOT an accuracy figure -- it is a watchdog.
      It reads zero by construction on survey day and tells you afterwards
      that a marker has been knocked off, the artwork has been bumped, or a
      vicon camera has moved. Anything over a few millimetres means re-survey.

  omron_platform vs its own reference
      Same idea for a thing that is allowed to move. The platform is parked on
      extended feet; this says whether it is still where it was parked.

  a vision frame vs a vicon frame
      This one is the interesting one, and it is zero by construction at the
      instant calib_room.py calibrates, because that is exactly what the
      calibration solved for. What it measures is everything that happens
      AFTERWARDS: rovio's drift, the camera being moved, alvar's noise on the
      bundle, and any error in the survey that ties the optical target to the
      room. It cannot separate those. It is still the number that decides
      whether a session's data is usable, which is why it is worth logging
      from the start of a session rather than discovering at the end.

A comparison between two frames that were both derived from the same
measurement is circular and will read zero no matter how wrong both are. The
node cannot tell; you have to.
"""
import collections
import sys

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Vector3


def angle_of(q):
    """Rotation angle of a quaternion, degrees, folded into [0, 180]."""
    w = min(1.0, abs(float(q.w)))
    return float(np.degrees(2.0 * np.arccos(w)))


class Pair(object):
    def __init__(self, spec, window):
        self.a = spec["a"]
        self.b = spec["b"]
        self.name = spec.get("name") or "%s_vs_%s" % (self.a, self.b)
        self.note = spec.get("note", "")
        self.err = rospy.Publisher("~%s/error" % self.name, Vector3, queue_size=1)
        self.delta = rospy.Publisher("~%s/delta" % self.name, TransformStamped,
                                     queue_size=1)
        self.hist = collections.deque(maxlen=window)
        self.misses = 0
        self.last_miss = ""


class TFCompare(object):
    def __init__(self):
        specs = rospy.get_param("~compare", None)
        if not specs:
            a, b = rospy.get_param("~a", ""), rospy.get_param("~b", "")
            if not a or not b:
                raise ValueError("set ~compare, or ~a and ~b")
            specs = [dict(a=a, b=b, name=rospy.get_param("~name", None))]
        window = int(rospy.get_param("~window", 200))
        self.timeout = rospy.Duration(float(rospy.get_param("~lookup_timeout", 0.2)))
        self.report_every = float(rospy.get_param("~report_every", 10.0))

        self.buffer = tf2_ros.Buffer(rospy.Duration(30.0))
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.pairs = [Pair(s, window) for s in specs]
        for p in self.pairs:
            rospy.loginfo("comparing %s <- %s as ~%s", p.a, p.b, p.name)

        rate = float(rospy.get_param("~rate", 5.0))
        rospy.Timer(rospy.Duration(1.0 / rate), self.tick)
        rospy.Timer(rospy.Duration(self.report_every), self.report)

    def tick(self, _):
        for p in self.pairs:
            try:
                # Time(0) is the latest available, which is what you want here:
                # the two routes are updated by different nodes at different
                # rates and insisting on a common stamp would just starve.
                tr = self.buffer.lookup_transform(p.a, p.b, rospy.Time(0), self.timeout)
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as e:
                p.misses += 1
                p.last_miss = str(e).strip().split("\n")[0]
                continue
            t = tr.transform.translation
            d_mm = 1000.0 * float(np.linalg.norm([t.x, t.y, t.z]))
            a_deg = angle_of(tr.transform.rotation)
            age = max(0.0, (rospy.Time.now() - tr.header.stamp).to_sec())
            p.hist.append((d_mm, a_deg))
            p.err.publish(Vector3(d_mm, a_deg, age))
            p.delta.publish(tr)

    def report(self, _):
        for p in self.pairs:
            if not p.hist:
                rospy.logwarn("%s: no lookups yet%s", p.name,
                              (" -- " + p.last_miss) if p.last_miss else "")
                continue
            H = np.array(p.hist)
            rospy.loginfo("%-28s %7.2f +- %5.2f mm   %6.3f +- %5.3f deg   "
                          "(n=%d, %d missed)", p.name,
                          H[:, 0].mean(), H[:, 0].std(),
                          H[:, 1].mean(), H[:, 1].std(), len(H), p.misses)


def main():
    rospy.init_node("tf_compare")
    try:
        TFCompare()
    except ValueError as e:
        rospy.logfatal("%s", e)
        return 1
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
