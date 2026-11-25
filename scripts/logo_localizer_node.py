#!/usr/bin/env python3
"""ROS1 node around LogoTracker: camera pose from the logo on the wall.

This is the thin part. All of the geometry, and all of the gates, live in
logo_tracker.py, which has no ROS in it and is checked by test_logo_tracker.py
against synthetic views. If the pose looks wrong, that test is where to argue
with it; this file only moves messages.

    rosrun ar_test logo_localizer_node.py _image:=/link_5/image_raw _width:=1.30
    rosrun ar_test logo_localizer_node.py _debug_image:=true _max_rate:=5

What it publishes:
    tf               camera optical frame -> {camera}_room, by default
    ar_pose_marker   ar_track_alvar's own message, so calib_room.py and
                     ar_visibility.py work against this exactly as they do
                     against a real bundle
    ~pose            geometry_msgs/PoseStamped, the logo in the camera frame
    ~quality         the inlier count, residual and orientation sigma, per frame
    ~debug/image     the frame with the logo outlined, only if _debug_image

The point of the default is that nothing downstream has to rotate anything:
drop this next to a camera, set ~camera, and it behaves like the alvar room
bundle. ~output:=logo instead publishes the logo's own frame (Y up, Z out of
the wall), which is the raw measurement and is NOT a room frame; ~output:=both
publishes the pair, which is what tf_compare.py wants.

The direction of the tf is deliberate: it publishes what it measured, as a
child of the camera. It does NOT publish the camera as a child, even though
that is the transform you actually want for localisation, because the camera
already has a parent in the robot's tree and a frame cannot have two.

WHY THE ROOM FRAME IS COMPOSED AND NOT JUST RENAMED.
calib_room.py wants a frame called {camera}_room sitting under the camera, so
that it can read {camera}_room <- {camera}_localmap and publish the inverse as
room -> {camera}_localmap. Pointing ~child_frame at {camera}_room would put the
LOGO's own frame there, and that frame is Y-up with Z out of the wall -- it is
not the room. Two things would then go wrong at once, quietly:

  * every camera calibrated off the logo would land in a frame rotated 90
    degrees from every camera calibrated off the alvar room bundle, and
  * calib_room.py keeps only the yaw of the rotation it reads (line 141),
    which is sound only because rovio's localmap is gravity-aligned and the
    room is Z-up. Feed it a frame whose Z points horizontally out of a wall
    and the flattening does not fail, it just returns something wrong.

So the node composes. It knows where the logo is in the room from the vicon
survey (config/hvl_logo_survey.yaml), and publishes

    camera -> {camera}_room  =  (camera -> logo) . (logo -> room)

which is a true, Z-up copy of the vicon room frame, measured through the logo.
Drop it next to the alvar bundle on another camera and both cameras calibrate
into the same room, because both frames now mean the vicon origin rather than
"wherever my target happens to be". That is also what makes link_3 and link_5
comparable at all -- see doc/vicon_bodies.md.

BANDWIDTH, if you run this on the main pc instead of the pi. ~max_rate throttles
the CPU, not the wifi: rospy still receives every frame the camera publishes and
then throws most of them away. To throttle the link you have to throttle at the
source, which is what logo_localizer_room.launch does -- a topic_tools/throttle
on the pi feeding a slow compressed topic, subscribed here with ~compressed.
One VGA mono JPEG is ~25 kB against a measured 127 kB/s of wifi, so 1 Hz fits
and 5 Hz does not.
"""
import os
import sys

import cv2
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from logo_tracker import LogoTracker, load_reference, resolve_path  # noqa: E402

DEFAULT_REFERENCE = "package://ar_test/markers/hvl_robotics_logo.png"
DEFAULT_SURVEY = "package://ar_test/config/hvl_logo_survey.yaml"


def mat_from_quat(q):
    x, y, z, w = np.asarray(q, dtype=np.float64) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quat_from_mat(R):
    """(x, y, z, w). Branches, so it survives a trace near -1 -- which this one
    reaches routinely, the room being rotated most of a half turn from a frame
    that points out of a wall."""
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
    q = np.array(q, dtype=np.float64)
    return q / np.linalg.norm(q)


def load_logo_in_room(path, key="hvl_logo"):
    """room -> logo from the vicon survey, as a 4x4. Returns the INVERSE too,
    which is the half this node actually multiplies by."""
    import yaml
    with open(path) as f:
        d = yaml.safe_load(f)[key]
    T = np.eye(4)
    T[:3, :3] = mat_from_quat(d["rotation_xyzw"])
    T[:3, 3] = np.asarray(d["translation"], dtype=np.float64)
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return T, Ti


def quaternion_from_rvec(rvec):
    """Rodrigues vector -> (x, y, z, w), without pulling in tf_conversions."""
    theta = float(np.linalg.norm(rvec))
    if theta < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    axis = np.asarray(rvec, dtype=np.float64).reshape(3) / theta
    s = np.sin(theta / 2.0)
    return float(axis[0] * s), float(axis[1] * s), float(axis[2] * s), float(np.cos(theta / 2.0))


class LogoLocalizerNode(object):
    def __init__(self):
        reference = resolve_path(rospy.get_param("~reference", DEFAULT_REFERENCE))
        width = rospy.get_param("~width", 1.30)
        # DEFAULTS TO THE ROOM FRAME, like ar_track_alvar's room bundle, so
        # what comes out is directly usable and nothing downstream has to
        # rotate it. ~output:=logo gets the old behaviour (the logo's own
        # frame, Y up and Z out of the wall) and ~output:=both gets the pair.
        self.camera = rospy.get_param("~camera", "camera")
        self.output = rospy.get_param("~output", "room")
        if self.output not in ("room", "logo", "both"):
            raise ValueError("~output is %r, want room, logo or both" % self.output)
        self.publish_tf = rospy.get_param("~publish_tf", True)
        self.child_frame = rospy.get_param("~child_frame", "hvl_logo")
        self.room_frame = rospy.get_param("~room_frame", "%s_room" % self.camera)
        if not self.publish_tf or self.output == "room":
            self.child_frame = ""
        if not self.publish_tf or self.output == "logo":
            self.room_frame = ""

        self.T_logo_room = None
        if self.room_frame:
            survey = resolve_path(rospy.get_param("~survey", DEFAULT_SURVEY))
            key = rospy.get_param("~survey_key", "hvl_logo")
            _, self.T_logo_room = load_logo_in_room(survey, key)
            rospy.loginfo("publishing %s (the vicon room, through the logo), "
                          "via %s:%s", self.room_frame, survey, key)
        if self.child_frame:
            rospy.loginfo("publishing %s (the logo's own frame: Y up, Z out of "
                          "the wall -- not a room frame)", self.child_frame)
        self.debug_image = rospy.get_param("~debug_image", False)
        max_rate = float(rospy.get_param("~max_rate", 10.0))
        self.min_period = rospy.Duration(1.0 / max_rate) if max_rate > 0 else rospy.Duration(0)

        rospy.loginfo("logo reference: %s", reference)
        self.tracker = LogoTracker(
            load_reference(reference), width,
            detector=rospy.get_param("~detector", "akaze"),
            ratio=rospy.get_param("~ratio", 0.8),
            min_inliers=rospy.get_param("~min_inliers", 15),
            max_rms_px=rospy.get_param("~max_rms_px", 3.0),
            max_rot_sigma_deg=rospy.get_param("~max_rot_sigma_deg", 3.0),
            upsample=rospy.get_param("~upsample", 2.0),
        )
        rospy.loginfo("logo is %.3f x %.3f m, %d reference features over %d scales, "
                      "frames upsampled %.1fx",
                      self.tracker.width_m, self.tracker.height_m,
                      len(self.tracker.ref_kp), len(self.tracker.pyramid),
                      self.tracker.upsample)

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.last_run = rospy.Time(0)
        self.n_seen = 0
        self.n_located = 0

        self.pose_pub = rospy.Publisher("~pose", PoseStamped, queue_size=1)
        self.quality_pub = rospy.Publisher("~quality", Vector3, queue_size=1)
        self.debug_pub = (rospy.Publisher("~debug/image_raw", Image, queue_size=1)
                          if self.debug_image else None)
        self.tf_pub = (tf2_ros.TransformBroadcaster()
                       if (self.child_frame or self.room_frame) else None)

        # ar_track_alvar's own message, because two things downstream gate on
        # it rather than on tf: calib_room.py refuses to calibrate unless
        # ar_pose_marker has carried a marker within the last second (its
        # SEEN_TIMEOUT), and diagnostics_schema/ar_visibility.py reads the same
        # topic to tell "alvar is down" from "the marker is out of view". The
        # logo is not a fiducial and has no id, but it is a target detected in
        # this frame at this moment, which is the only thing either of them is
        # asking. ~marker_id is what shows up as "bundle ids seen last".
        self.ar_pub = None
        if rospy.get_param("~publish_ar_pose", True):
            try:
                from ar_track_alvar_msgs.msg import AlvarMarker, AlvarMarkers
            except ImportError as e:
                rospy.logwarn("no ar_track_alvar_msgs (%s); calib_room.py will "
                              "refuse to calibrate off this node", e)
            else:
                self.AlvarMarker, self.AlvarMarkers = AlvarMarker, AlvarMarkers
                self.marker_id = int(rospy.get_param("~marker_id", 0))
                self.ar_pub = rospy.Publisher("ar_pose_marker", AlvarMarkers,
                                              queue_size=1)

        info_topic = rospy.get_param("~camera_info", "camera_info")
        image_topic = rospy.get_param("~image", "image_raw")
        self.compressed = bool(rospy.get_param("~compressed", False))
        # One camera_info is all this needs -- the intrinsics do not change
        # while the node runs. Over wifi the stream is 30 Hz of identical
        # 600-byte messages, about 15% of the link, so by default it listens
        # once and hangs up. Set ~resubscribe_info to keep listening if you are
        # changing resolution underneath it.
        self.keep_info = bool(rospy.get_param("~resubscribe_info", False))
        self.info_sub = rospy.Subscriber(info_topic, CameraInfo, self.on_info,
                                         queue_size=1)
        # buff_size well over one frame: without it rospy buffers a backlog and
        # the poses come out of the past, which on a moving arm is worse than
        # dropping them.
        rospy.Subscriber(image_topic,
                         CompressedImage if self.compressed else Image,
                         self.on_image, queue_size=1, buff_size=2 ** 24)
        rospy.loginfo("waiting for %s (%s) and %s", image_topic,
                      "compressed" if self.compressed else "raw", info_topic)

    def on_info(self, msg):
        if self.K is None:
            rospy.loginfo("got camera info: %dx%d", msg.width, msg.height)
        self.K = np.array(msg.K, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.D, dtype=np.float64).reshape(1, -1) if len(msg.D) else None
        if not self.keep_info and self.info_sub is not None:
            self.info_sub.unregister()
            self.info_sub = None

    def on_image(self, msg):
        if self.K is None:
            rospy.logwarn_throttle(5.0, "no camera_info yet, cannot scale anything")
            return
        now = rospy.Time.now()
        if now - self.last_run < self.min_period:
            return
        self.last_run = now
        self.n_seen += 1

        try:
            if self.compressed:
                # Not cv_bridge: compressed_imgmsg_to_cv2 decodes the JPEG and
                # then colour-converts on the assumption that it came out with
                # three channels, so a mono8 camera (which is what these are)
                # dies on "Invalid number of channels ... scn is 1". imdecode
                # with IMREAD_GRAYSCALE handles both and skips a conversion.
                frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8),
                                     cv2.IMREAD_GRAYSCALE)
                if frame is None:
                    raise ValueError("could not decode %s" % msg.format)
            else:
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except Exception as e:                      # noqa: BLE001 - cv_bridge raises broadly
            rospy.logerr_throttle(5.0, "cv_bridge: %s", e)
            return

        pose = self.tracker.locate(frame, self.K, self.D)
        if pose is None:
            rospy.loginfo_throttle(5.0, "no logo: %s", self.tracker.last_reason)
        else:
            self.n_located += 1
            self.publish(msg.header, pose)
        if self.debug_pub is not None:
            dbg = self.tracker.draw(frame, pose, self.K, self.D)
            out = self.bridge.cv2_to_imgmsg(dbg, encoding="bgr8")
            out.header = msg.header
            self.debug_pub.publish(out)

    def publish(self, header, pose):
        x, y, z = (float(v) for v in pose.tvec.reshape(3))
        qx, qy, qz, qw = quaternion_from_rvec(pose.rvec)

        ps = PoseStamped()
        ps.header = header
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        self.pose_pub.publish(ps)

        # Not a real Vector3, just three numbers that belong together and want
        # plotting next to each other in rqt when the pose starts misbehaving.
        self.quality_pub.publish(Vector3(pose.n_inliers, pose.rms_px, pose.rot_sigma_deg))

        out = ps.pose
        if self.child_frame:
            t = TransformStamped()
            t.header = header
            t.child_frame_id = self.child_frame
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.translation.z = z
            t.transform.rotation.x, t.transform.rotation.y = qx, qy
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf_pub.sendTransform(t)

        if self.T_logo_room is not None:
            # camera -> room = (camera -> logo) . (logo -> room). The second
            # factor is the vicon survey, so the frame that comes out is the
            # vicon room origin and not the logo. See the module docstring for
            # why calib_room.py needs it that way round.
            T_cam_logo = np.eye(4)
            T_cam_logo[:3, :3] = mat_from_quat([qx, qy, qz, qw])
            T_cam_logo[:3, 3] = pose.tvec.reshape(3)
            T = T_cam_logo @ self.T_logo_room
            q = quat_from_mat(T[:3, :3])
            r = TransformStamped()
            r.header = header
            r.child_frame_id = self.room_frame
            r.transform.translation.x = float(T[0, 3])
            r.transform.translation.y = float(T[1, 3])
            r.transform.translation.z = float(T[2, 3])
            r.transform.rotation.x, r.transform.rotation.y = float(q[0]), float(q[1])
            r.transform.rotation.z, r.transform.rotation.w = float(q[2]), float(q[3])
            self.tf_pub.sendTransform(r)
            # What ar_pose_marker then carries is this, the room, so the
            # message and the tf cannot disagree about what was measured.
            out = PoseStamped().pose
            out.position.x, out.position.y = float(T[0, 3]), float(T[1, 3])
            out.position.z = float(T[2, 3])
            out.orientation.x, out.orientation.y = float(q[0]), float(q[1])
            out.orientation.z, out.orientation.w = float(q[2]), float(q[3])

        if self.ar_pub is not None:
            m = self.AlvarMarker()
            m.header = header
            m.id = self.marker_id
            m.confidence = int(pose.n_inliers)
            m.pose.header = header
            m.pose.pose = out
            msg = self.AlvarMarkers()
            msg.header = header
            msg.markers = [m]
            self.ar_pub.publish(msg)

        rospy.loginfo_throttle(
            2.0, "logo at %.2f m, %d inliers, rms %.2f px, rot sigma %.2f deg (%d/%d frames)",
            pose.distance, pose.n_inliers, pose.rms_px, pose.rot_sigma_deg,
            self.n_located, self.n_seen)


def main():
    rospy.init_node("logo_localizer")
    try:
        LogoLocalizerNode()
    except (IOError, ValueError) as e:
        rospy.logfatal("%s", e)
        return 1
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
