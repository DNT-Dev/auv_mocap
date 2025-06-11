#include "geometry_msgs/TransformStamped.h"
#include "opencv2/calib3d.hpp"
#include "opencv2/core/matx.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include <tf2/LinearMath/Transform.h>

// In mocap/utils.hpp or directly in your .cpp file
void quaternionFromRvecs(const cv::Vec3d &rvec,
                         tf2::Quaternion &q) { // Changed Vec3f to Vec3d
  cv::Mat rotation_matrix;
  cv::Rodrigues(rvec, rotation_matrix); // Now rvec is Vec3d, so rotation_matrix
                                        // will be CV_64F by default

  // The .at<double> calls are now correct because rotation_matrix is CV_64F
  tf2::Matrix3x3 tf_rotation(
      rotation_matrix.at<double>(0, 0), rotation_matrix.at<double>(0, 1),
      rotation_matrix.at<double>(0, 2), rotation_matrix.at<double>(1, 0),
      rotation_matrix.at<double>(1, 1), rotation_matrix.at<double>(1, 2),
      rotation_matrix.at<double>(2, 0), rotation_matrix.at<double>(2, 1),
      rotation_matrix.at<double>(2, 2));

  tf_rotation.getRotation(q);
  q = q.normalized(); // Keep this line as a safeguard
}

void transformStampedToTransform(const geometry_msgs::TransformStamped &msg,
                                 tf2::Transform &tf) {
  tf2::Vector3 translation(msg.transform.translation.x,
                           msg.transform.translation.y,
                           msg.transform.translation.z);
  tf2::Quaternion rotation(msg.transform.rotation.x, msg.transform.rotation.y,
                           msg.transform.rotation.z, msg.transform.rotation.w);
  tf.setOrigin(translation);
  tf.setRotation(rotation);
}

void transformToTransformStamped(const tf2::Transform &tf,
                                 geometry_msgs::TransformStamped &msg) {
  msg.transform.translation.x = tf.getOrigin().x();
  msg.transform.translation.y = tf.getOrigin().y();
  msg.transform.translation.z = tf.getOrigin().z();

  msg.transform.rotation.x = tf.getRotation().x();
  msg.transform.rotation.y = tf.getRotation().y();
  msg.transform.rotation.z = tf.getRotation().z();
  msg.transform.rotation.w = tf.getRotation().w();
}