#!/usr/bin/env python3

import rospy
import tf
import tf2_ros
from geometry_msgs.msg import TransformStamped

def aruco_tf_publisher():
    # Initialize the ROS node
    rospy.init_node('aruco_tf_publisher', anonymous=True)

    # Create a TransformBroadcaster object
    # tf2_ros.TransformBroadcaster is the modern way to publish TF in ROS1
    br = tf2_ros.TransformBroadcaster()

    # Set the publishing rate (e.g., 10 Hz)
    rate = rospy.Rate(10) # 10 Hz

    rospy.loginfo("Starting ArUco marker TF publisher...")

    while not rospy.is_shutdown():
        # --- Transform for Camera 1 ---
        t_cam1 = TransformStamped()
        t_cam1.header.stamp = rospy.Time.now()
        t_cam1.header.frame_id = "world" # Parent frame
        t_cam1.child_frame_id = "aruco_marker_0_from_camera_1" # Child frame

        # Set translation (x, y, z) to (0, 0, 0)
        t_cam1.transform.translation.x = 0.0
        t_cam1.transform.translation.y = 0.0
        t_cam1.transform.translation.z = 0.0

        # Set rotation (quaternion: x, y, z, w) to identity (no rotation)
        # An identity quaternion is (0, 0, 0, 1)
        t_cam1.transform.rotation.x = 0.0
        t_cam1.transform.rotation.y = 0.0
        t_cam1.transform.rotation.z = 0.0
        t_cam1.transform.rotation.w = 1.0

        # Publish the transform
        br.sendTransform(t_cam1)

        # --- Transform for Camera 2 ---
        t_cam2 = TransformStamped()
        t_cam2.header.stamp = rospy.Time.now()
        t_cam2.header.frame_id = "world" # Parent frame
        t_cam2.child_frame_id = "aruco_marker_0_from_camera_2" # Child frame

        # Set translation (x, y, z) to (0, 0, 0)
        t_cam2.transform.translation.x = 0.0
        t_cam2.transform.translation.y = 0.0
        t_cam2.transform.translation.z = 0.0

        # Set rotation (quaternion: x, y, z, w) to identity (no rotation)
        t_cam2.transform.rotation.x = 0.0
        t_cam2.transform.rotation.y = 0.0
        t_cam2.transform.rotation.z = 0.0
        t_cam2.transform.rotation.w = 1.0

        # Publish the transform
        br.sendTransform(t_cam2)

        # --- Transform for Camera 3 ---
        t_cam3 = TransformStamped()
        t_cam3.header.stamp = rospy.Time.now()
        t_cam3.header.frame_id = "world" # Parent frame
        t_cam3.child_frame_id = "aruco_marker_0_from_camera_3" # Child frame

        # Set translation (x, y, z) to (0, 0, 0)
        t_cam3.transform.translation.x = 0.0
        t_cam3.transform.translation.y = 0.0
        t_cam3.transform.translation.z = 0.0

        # Set rotation (quaternion: x, y, z, w) to identity (no rotation)
        t_cam3.transform.rotation.x = 0.0
        t_cam3.transform.rotation.y = 0.0
        t_cam3.transform.rotation.z = 0.0
        t_cam3.transform.rotation.w = 1.0

        # Publish the transform
        br.sendTransform(t_cam3)

        # Sleep to maintain the desired publishing rate
        rate.sleep()

if __name__ == '__main__':
    try:
        aruco_tf_publisher()
    except rospy.ROSInterruptException:
        pass
