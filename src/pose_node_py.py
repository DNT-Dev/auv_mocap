#!/usr/bin/env python3

import rospy
import tf2_ros
import tf.transformations as tft
import geometry_msgs.msg
import numpy as np
from scipy.spatial.transform import Rotation as R
import threading
import time
from six.moves import reduce # For Python 3 compatibility for reduce

# Equivalent of the C++ rotationMean using scipy.spatial.transform.Rotation.mean
# The C++ version had a specific way of constructing the quaternion from the eigenvector.
# scipy's Rotation.mean is a robust method for averaging rotations.
# We assume uniform weights as the C++ version defaults to this in AverageEstimator.
def rotation_mean_scipy(rotations_list_scipy):
    if not rotations_list_scipy:
        raise ValueError("Mean of an empty rotation set is undefined.")
    # Ensure all rotations are valid scipy Rotation objects
    # The .mean() method handles averaging correctly.
    return R.concatenate(rotations_list_scipy).mean()

def wait_till_ready(tf_buffer, num_cameras):
    rospy.loginfo("Waiting for TF transforms to be ready...")
    while not rospy.is_shutdown():
        num_ready = 0
        for i in range(num_cameras):
            camera_id = i + 1
            target_frame = "camera_" + str(camera_id)
            source_frame = "aruco_marker_0_from_camera_" + str(camera_id)
            try:
                # Check if transform is available
                if tf_buffer.can_transform(target_frame, source_frame, rospy.Time(0), timeout=rospy.Duration(0.1)):
                    num_ready += 1
                else:
                    rospy.logwarn_throttle(5.0, "Waiting for camera %d to be ready... (Cannot transform from %s to %s)" % (camera_id, source_frame, target_frame))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                rospy.logwarn_throttle(5.0, "Exception while checking transform for camera %d: %s" % (camera_id, e))
        
        if num_ready == num_cameras:
            rospy.loginfo("All cameras are ready for initial check.")
            break
        else:
            rospy.logwarn_throttle(5.0, "Waiting for %d/%d cameras to be ready..." % (num_ready, num_cameras))
            time.sleep(1.0)

def transform_to_matrix(transform_msg: geometry_msgs.msg.Transform): # Changed from TransformStamped
    """Convert geometry_msgs/Transform to a 4x4 transformation matrix."""
    translation = transform_msg.translation # Directly use transform_msg
    rotation = transform_msg.rotation

    # Convert quaternion to matrix
    quat = [rotation.x, rotation.y, rotation.z, rotation.w]
    trans = [translation.x, translation.y, translation.z]
    matrix = tft.quaternion_matrix(quat)
    matrix[0:3, 3] = trans
    return matrix

class StateEstimator(object):
    def __init__(self, nh):
        self.translations = []  # List of numpy arrays [x,y,z]
        self.rotations = []     # List of scipy.spatial.transform.Rotation objects
        self.m0_to_m1_pub = tf2_ros.TransformBroadcaster()  # Publisher for the averaged transform
        # self.m0_to_m1_pub = nh.Publisher("m0_to_m1", geometry_msgs.msg.TransformStamped, queue_size=10)

    def computation(self):
        pass

    def add_transform(self, transform_matrix: np.ndarray): # Changed parameter
        # transform_matrix is a 4x4 numpy ndarray
        # Extract translation from the matrix (last column, first 3 rows)
        translation_vector = transform_matrix[0:3, 3]
        self.translations.append(translation_vector)
        
        # Extract rotation matrix (top-left 3x3 submatrix) and convert to scipy Rotation object
        rotation_matrix_3x3 = transform_matrix[0:3, 0:3]
        scipy_rot = R.from_matrix(rotation_matrix_3x3)
        self.rotations.append(scipy_rot)

class AverageEstimator(StateEstimator):
    def __init__(self, nh):
        super(AverageEstimator, self).__init__(nh)

    def computation(self):
        if not self.translations or not self.rotations:
            rospy.logwarn_throttle(1.0, "No transforms received yet, skipping computation.")
            return

        # Average translations
        avg_translation = np.mean(np.array(self.translations), axis=0)

        # Average rotations using scipy
        try:
            mean_rotation_scipy = rotation_mean_scipy(self.rotations)
            mean_quat_xyzw = mean_rotation_scipy.as_quat(True) # [x,y,z,w]
        except ValueError as e:
            rospy.logerr("Error computing mean rotation: %s" % e)
            return

        msg = geometry_msgs.msg.TransformStamped()
        msg.header.stamp = rospy.Time.now()
        # These frame_ids are taken directly from the C++ code
        msg.child_frame_id = "aruco_marker_1_from_0_for_all_cameras"
        msg.header.frame_id = "world"
        
        msg.transform.translation.x = avg_translation[0]
        msg.transform.translation.y = avg_translation[1]
        msg.transform.translation.z = avg_translation[2]

        msg.transform.rotation.x = mean_quat_xyzw[0]
        msg.transform.rotation.y = mean_quat_xyzw[1]
        msg.transform.rotation.z = mean_quat_xyzw[2]
        msg.transform.rotation.w = mean_quat_xyzw[3]

        self.m0_to_m1_pub.sendTransform(msg)
        rospy.loginfo("Published averaged transform: %s" % msg)

def computation_loop(state_estimator, rate_val):
    rate = rospy.Rate(rate_val)
    while not rospy.is_shutdown():
        state_estimator.computation()
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            rospy.loginfo("Computation thread interrupted.")
            break

def main():
    rospy.init_node("aruco_pose_estimator_py")
    
    # Using rospy as NodeHandle equivalent for parameters and publishers
    state_estimator = AverageEstimator(rospy)

    num_cameras = rospy.get_param("~num_cameras", 3)
    loop_rate = rospy.get_param("~loop_rate", 10) # Hz for the main TF lookup loop
    computation_rate = rospy.get_param("~computation_rate", 10) # Hz for the computation loop

    tf_buffer = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buffer)
    tf_br = tf2_ros.TransformBroadcaster()

    # Initial wait for TFs to be available (optional, but good practice)
    # The C++ code has a waitTillReady that checks for a specific transform.
    # Replicating a simplified version:
    # wait_till_ready(tf_buffer, num_cameras) # This was for a different transform name.
    # The main loop will handle waiting for specific transforms.
    rospy.loginfo("Pose estimator node started. num_cameras: %d", num_cameras)

    computation_thread = threading.Thread(target=computation_loop, args=(state_estimator, computation_rate))
    computation_thread.daemon = True # Allow main program to exit even if thread is running
    computation_thread.start()

    rate = rospy.Rate(loop_rate)
    while not rospy.is_shutdown():
        for i in range(num_cameras):
            camera_id = i + 1
            
            # Frame names from the C++ code
            # lookupTransform(target_frame, source_frame, ...)
            # target_frame is the parent in the returned transform's header.frame_id
            # source_frame is the child in the returned transform's child_frame_id
            target_lookup_frame = "aruco_marker_1_from_camera_" + str(camera_id)
            source_lookup_frame = "aruco_marker_0_from_camera_" + str(camera_id)

            try:
                if not tf_buffer.can_transform(target_lookup_frame, source_lookup_frame, rospy.Time(0), timeout=rospy.Duration(0.1)):
                    rospy.logwarn_throttle(2.0, "Cannot transform from %s to %s for camera %d. Waiting..." % (source_lookup_frame, target_lookup_frame, camera_id))
                    continue

                m0_to_m1_stamped_msg = tf_buffer.lookup_transform(
                    target_lookup_frame,
                    source_lookup_frame,
                    rospy.Time(0) # Get the latest available transform
                )

                # Get the transform from m0 to m1
                transform_msg = m0_to_m1_stamped_msg.transform # This is geometry_msgs.msg.Transform

                # Convert geometry_msgs.msg.Transform to a 4x4 numpy matrix
                transform_matrix_4x4 = np.linalg.inv(transform_to_matrix(transform_msg))

                # The transform m0_to_m1 is T_{target_lookup_frame <-- source_lookup_frame}
                # i.e., T_{m1_camX <-- m0_camX}

                # Add this transform matrix to the state estimator
                state_estimator.add_transform(transform_matrix_4x4)

                # Now, broadcast a potentially re-framed transform, as in the C++ code
                # The C++ code does:
                # m0_to_m1_msg.child_frame_id = "aruco_marker_1_from_0_for_camera_" + std::to_string(cameraId);
                # m0_to_m1_msg.header.frame_id = "aruco_marker_1_from_camera_" + std::to_string(cameraId); (already this)
                # tf_br.sendTransform(m0_to_m1_msg);
                
                # Create a new TransformStamped for broadcasting to avoid modifying the original
                broadcast_msg = geometry_msgs.msg.TransformStamped()
                broadcast_msg.header.stamp = rospy.Time.now() # Use current time for broadcast
                broadcast_msg.header.frame_id = target_lookup_frame # Parent: "aruco_marker_1_from_camera_X"
                broadcast_msg.child_frame_id = "aruco_marker_1_from_0_for_camera_" + str(camera_id) # New child name
                broadcast_msg.transform = m0_to_m1_stamped_msg.transform # Use the same transform values
                
                tf_br.sendTransform(broadcast_msg)

            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
                rospy.logwarn_throttle(2.0, "Could not get transform for camera %d (%s to %s): %s" % (camera_id, source_lookup_frame, target_lookup_frame, ex))
                continue
            except Exception as e:
                rospy.logerr("An unexpected error occurred in main loop for camera %d: %s" % (camera_id, e))


        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            rospy.loginfo("Main loop interrupted.")
            break
            
    rospy.loginfo("Shutting down aruco_pose_estimator_py.")
    if computation_thread.is_alive():
        computation_thread.join(timeout=1.0) # Wait for thread to finish

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logfatal("Unhandled exception in main: %s", e)

