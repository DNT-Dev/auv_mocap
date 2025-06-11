#!/usr/bin/env python3

import rospy
import tf2_ros
import geometry_msgs.msg

def static_broadcaster():
    rospy.init_node('static_tf2_broadcaster')

    broadcaster = tf2_ros.StaticTransformBroadcaster()
 
    static_transformStamped_cam0 = geometry_msgs.msg.TransformStamped()
    static_transformStamped_cam0.header.stamp = rospy.Time.now()
    static_transformStamped_cam0.header.frame_id = "world"
    static_transformStamped_cam0.child_frame_id = "camera_1"

    static_transformStamped_cam0.transform.translation.x = 1
    static_transformStamped_cam0.transform.translation.y = 1
    static_transformStamped_cam0.transform.translation.z = 0
    static_transformStamped_cam0.transform.rotation.x = 0
    static_transformStamped_cam0.transform.rotation.y = 0
    static_transformStamped_cam0.transform.rotation.z = 0
    static_transformStamped_cam0.transform.rotation.w = 1

    static_transformStamped_cam1 = geometry_msgs.msg.TransformStamped()
    static_transformStamped_cam1.header.stamp = rospy.Time.now()
    static_transformStamped_cam1.header.frame_id = "world"
    static_transformStamped_cam1.child_frame_id = "camera_2"

    static_transformStamped_cam1.transform.translation.x = 1
    static_transformStamped_cam1.transform.translation.y = -1
    static_transformStamped_cam1.transform.translation.z = 0
    static_transformStamped_cam1.transform.rotation.x = 0
    static_transformStamped_cam1.transform.rotation.y = 0
    static_transformStamped_cam1.transform.rotation.z = 0
    static_transformStamped_cam1.transform.rotation.w = 1

    static_transformStamped_cam2 = geometry_msgs.msg.TransformStamped()
    static_transformStamped_cam2.header.stamp = rospy.Time.now()
    static_transformStamped_cam2.header.frame_id = "world"
    static_transformStamped_cam2.child_frame_id = "camera_3"

    static_transformStamped_cam2.transform.translation.x = 0
    static_transformStamped_cam2.transform.translation.y = 0
    static_transformStamped_cam2.transform.translation.z = 1
    static_transformStamped_cam2.transform.rotation.x = 0
    static_transformStamped_cam2.transform.rotation.y = 0
    static_transformStamped_cam2.transform.rotation.z = 0
    static_transformStamped_cam2.transform.rotation.w = 1

    broadcaster.sendTransform(static_transformStamped_cam2)
    broadcaster.sendTransform(static_transformStamped_cam0)
    broadcaster.sendTransform(static_transformStamped_cam1)

    rospy.spin()

if __name__ == '__main__':
    static_broadcaster()

