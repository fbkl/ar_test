#!/usr/bin/env python3
"""ROS1 node around LogoTracker: camera pose from the logo on the wall.

This is the thin part. All of the geometry, and all of the gates, live in
logo_tracker.py, which has no ROS in it and is checked by test_logo_tracker.py
against synthetic views. If the pose looks wrong, that test is where to argue
with it; this file only moves messages.

    rosrun ar_test logo_localizer_node.py _image:=/link_5/image_raw _width:=1.30
    rosrun ar_test logo_localizer_node.py _debug_image:=true _max_rate:=5

What it publishes:
    ~pose          geometry_msgs/PoseStamped, the logo in the camera frame
    ~quality       the inlier count, residual and orientation sigma, per frame
    ~debug/image   the frame with the logo outlined, only if _debug_image
    tf             camera optical frame -> ~child_frame, unless _publish_tf:=false

The direction of the tf is deliberate: it publishes what it measured, the logo
as a child of the camera. It does NOT publish the camera as a child of the logo,
even though that is the transform you actually want for localisation, because
the camera already has a parent in the robot's tree and a frame cannot have two.
Close the loop outside: once the logo is surveyed in vicon, a static publisher
from the vicon origin to the logo plus this measurement gives you the camera in
the room, and more usefully the disagreement between that and the arm's forward
kinematics, which is the number worth looking at.
"""
import os
import sys

import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from logo_tracker import LogoTracker, load_reference, resolve_path  # noqa: E402

DEFAULT_REFERENCE = "package://ar_test/markers/hvl_robotics_logo.png"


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
        self.child_frame = rospy.get_param("~child_frame", "hvl_logo")
        self.publish_tf = rospy.get_param("~publish_tf", True)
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
        self.tf_pub = tf2_ros.TransformBroadcaster() if self.publish_tf else None

        info_topic = rospy.get_param("~camera_info", "camera_info")
        image_topic = rospy.get_param("~image", "image_raw")
        rospy.Subscriber(info_topic, CameraInfo, self.on_info, queue_size=1)
        # buff_size well over one frame: without it rospy buffers a backlog and
        # the poses come out of the past, which on a moving arm is worse than
        # dropping them.
        rospy.Subscriber(image_topic, Image, self.on_image, queue_size=1,
                         buff_size=2 ** 24)
        rospy.loginfo("waiting for %s and %s", image_topic, info_topic)

    def on_info(self, msg):
        if self.K is None:
            rospy.loginfo("got camera info: %dx%d", msg.width, msg.height)
        self.K = np.array(msg.K, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.D, dtype=np.float64).reshape(1, -1) if len(msg.D) else None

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

        if self.tf_pub is not None:
            t = TransformStamped()
            t.header = header
            t.child_frame_id = self.child_frame
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.translation.z = z
            t.transform.rotation.x, t.transform.rotation.y = qx, qy
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf_pub.sendTransform(t)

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
