#!/usr/bin/env python3
"""Publish tf for things vicon can see but cannot name.

Reads the unlabelled markers off /vicon/markers, finds each surveyed
constellation in the cloud (vicon_bodies.py does the matching), and broadcasts
parent -> frame for it. That is the whole node. It needs no Nexus subject, no
.vsk and no labelling pass, which matters because labelling is the part that
keeps not working.

    roslaunch ar_test vicon_bodies.launch
    rosrun ar_test vicon_body_tf.py _bodies:=package://ar_test/config/vicon_bodies

Published per body <name>:
    tf              <parent> -> <frame>, at ~rate
    ~<name>/fit     Vector3 (residual mm, markers matched, 1 if ambiguous)
    diagnostics     says out loud when a body has gone missing

WHY RATE-LIMITED AND NOT EVERY FRAME. Vicon runs at 100-200 Hz and none of
these bodies move at that rate -- the wall never moves and the platform moves
when somebody pushes it. Publishing every frame would put a hundred redundant
transforms a second into a tf tree that is already carrying two cameras over
wifi. The default 5 Hz catches a platform being shoved across the room and
costs nothing.

NOT STATIC ON PURPOSE. These could be latched static transforms -- the wall
logo certainly could. They are not, because a static transform would still be
asserting the platform is parked twenty minutes after somebody rolled it away,
and a stale tf that looks healthy is worse than a missing one. If you want the
static behaviour for a body that genuinely cannot move, set ~latch_after and it
will publish that many fits and then shut up.
"""
import os
import sys

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Vector3

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vicon_bodies import fit_body, load_bodies, quat_xyzw  # noqa: E402

DEFAULT_BODIES = "package://ar_test/config/vicon_bodies"


def resolve(path):
    """package://pkg/rest -> absolute. Resolved here, in the process that opens
    the file, so it still works when a node is sent to another machine."""
    if not path.startswith("package://"):
        return os.path.expanduser(path)
    pkg, _, rest = path[len("package://"):].partition("/")
    import rospkg
    return os.path.join(rospkg.RosPack().get_path(pkg), rest)


class ViconBodyTF(object):
    def __init__(self):
        paths = [resolve(p.strip()) for p in
                 rospy.get_param("~bodies", DEFAULT_BODIES).split(",") if p.strip()]
        self.bodies = load_bodies(paths)
        if not self.bodies:
            raise IOError("no body definitions under %s" % paths)
        self.scale = float(rospy.get_param("~marker_scale", 0.001))  # vicon mm -> m
        self.max_rms = float(rospy.get_param("~max_rms_mm", 10.0)) / 1000.0
        self.latch_after = int(rospy.get_param("~latch_after", 0))
        rate = float(rospy.get_param("~rate", 5.0))
        self.min_period = rospy.Duration(1.0 / rate) if rate > 0 else rospy.Duration(0)
        self.last_run = rospy.Time(0)

        self.br = tf2_ros.TransformBroadcaster()
        self.static_br = tf2_ros.StaticTransformBroadcaster()
        # Noetic's StaticTransformBroadcaster publishes ONE latched message and
        # replaces it on every call, so a second sendTransform silently drops
        # the first as far as any late subscriber is concerned. Keep the whole
        # set here and resend all of it.
        self.statics = []
        self.state = {}
        for b in self.bodies:
            self.state[b.name] = dict(
                prior=b.reference, n=0, last_ok=None, latched=False,
                pub=rospy.Publisher("~%s/fit" % b.name, Vector3, queue_size=1))
            rospy.loginfo("body %-18s %d markers, tol %.2f mm, %s at vicon %s -> %s",
                          b.name, len(b.markers), 1000 * b.tol_m, b.parent,
                          np.round(b.room_in_map, 3).tolist(), b.frame)

        # The surveyed pose as a frame of its own, so "has it moved since the
        # survey" is an ordinary tf lookup instead of a special case. Static,
        # because it is a record of a past measurement and is never updated.
        if rospy.get_param("~publish_reference", True):
            stamped = []
            for b in self.bodies:
                if b.reference is None:
                    continue
                R, t = b.reference
                tr = TransformStamped()
                tr.header.stamp = rospy.Time.now()
                tr.header.frame_id = b.parent
                tr.child_frame_id = b.frame + "_surveyed"
                tr.transform.translation.x = float(t[0])
                tr.transform.translation.y = float(t[1])
                tr.transform.translation.z = float(t[2])
                q = quat_xyzw(R)
                tr.transform.rotation.x, tr.transform.rotation.y = float(q[0]), float(q[1])
                tr.transform.rotation.z, tr.transform.rotation.w = float(q[2]), float(q[3])
                stamped.append(tr)
            for tr in stamped:
                self.send_static(tr)
            if stamped:
                rospy.loginfo("published %d _surveyed reference frame(s)", len(stamped))

        topic = rospy.get_param("~topic", "/vicon/markers")
        from vicon_bridge.msg import Markers
        rospy.Subscriber(topic, Markers, self.on_markers, queue_size=1)
        rospy.Timer(rospy.Duration(5.0), self.report)
        rospy.loginfo("waiting for %s", topic)

    def on_markers(self, msg):
        now = rospy.Time.now()
        if now - self.last_run < self.min_period:
            return
        self.last_run = now

        V = np.array([[m.translation.x, m.translation.y, m.translation.z]
                      for m in msg.markers if not m.marker_name and not m.occluded],
                     dtype=float).reshape(-1, 3) * self.scale
        if len(V) == 0:
            rospy.logwarn_throttle(10.0, "no unlabelled markers in the volume")
            return

        for b in self.bodies:
            # Into the body file's own parent frame before matching. Skipping
            # this fits perfectly and publishes a pose a metre out, with a
            # sub-millimetre residual to say how well it did it.
            P = V - b.room_in_map
            st = self.state[b.name]
            if st["latched"]:
                continue
            fit = fit_body(P, b.markers, b.tol_m, prior=st["prior"])
            if fit is None:
                rospy.logwarn_throttle(
                    10.0, "%s: not found among %d unlabelled markers "
                          "(occluded? markers knocked off?)", b.name, len(P))
                continue
            if fit["rms"] > self.max_rms:
                rospy.logwarn_throttle(
                    10.0, "%s: best fit is %.1f mm, over the %.1f mm limit -- "
                          "refusing it", b.name, 1000 * fit["rms"], 1000 * self.max_rms)
                continue
            if fit["ambiguous"]:
                rospy.logwarn_throttle(
                    30.0, "%s: %d assignments fit equally well; resolved by "
                          "continuity. Move a marker and re-survey.",
                          b.name, fit["n_fits"])

            st["prior"] = (fit["R"], fit["t"])
            st["n"] += 1
            st["last_ok"] = now
            st["pub"].publish(Vector3(1000 * fit["rms"], len(fit["idx"]),
                                      1.0 if fit["ambiguous"] else 0.0))

            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = b.parent
            t.child_frame_id = b.frame
            t.transform.translation.x = float(fit["t"][0])
            t.transform.translation.y = float(fit["t"][1])
            t.transform.translation.z = float(fit["t"][2])
            q = quat_xyzw(fit["R"])
            t.transform.rotation.x, t.transform.rotation.y = float(q[0]), float(q[1])
            t.transform.rotation.z, t.transform.rotation.w = float(q[2]), float(q[3])

            if self.latch_after and st["n"] >= self.latch_after:
                self.send_static(t)
                st["latched"] = True
                rospy.loginfo("%s latched as a static transform after %d fits",
                              b.name, st["n"])
            else:
                self.br.sendTransform(t)

    def send_static(self, tr):
        self.statics = [x for x in self.statics if x.child_frame_id != tr.child_frame_id]
        self.statics.append(tr)
        self.static_br.sendTransform(self.statics)

    def report(self, _):
        now = rospy.Time.now()
        for b in self.bodies:
            st = self.state[b.name]
            if st["latched"]:
                continue
            if st["last_ok"] is None:
                rospy.logwarn("%s: never found", b.name)
            elif (now - st["last_ok"]).to_sec() > 5.0:
                rospy.logwarn("%s: last seen %.0f s ago",
                              b.name, (now - st["last_ok"]).to_sec())


def main():
    rospy.init_node("vicon_body_tf")
    try:
        ViconBodyTF()
    except (IOError, KeyError, ValueError) as e:
        rospy.logfatal("%s", e)
        return 1
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
