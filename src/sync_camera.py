import rospy
import tf2_msgs.msg


rospy.init_node("sync_camera")
rate = rospy.Rate(10)  # 10 Hz

tf2_buffer = tf2_ros.Buffer()
tf2_listener = tf2_ros.TransformListener(tf2_buffer)
