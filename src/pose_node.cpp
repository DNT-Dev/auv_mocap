#include "geometry_msgs/TransformStamped.h"
#include "mocap/utils.hpp"
#include "ros/init.h"
#include "ros/node_handle.h"
#include "ros/publisher.h"
#include "ros/time.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include <numeric>
#include <ros/ros.h>
#include <string>
#include <tf2/LinearMath/Transform.h>
#include <stdexcept>
#include <vector>
#include <Eigen/Dense>    // For Matrix, Vector, SVD
#include <Eigen/Geometry> // For Quaternion, AngleAxis

Eigen::Quaterniond rotationMean(
    const std::vector<Eigen::Quaterniond>& rotations,
    const std::vector<double>& weights = std::vector<double>())
{
    if (rotations.empty())
    {
        throw std::invalid_argument("Mean of an empty rotation set is undefined.");
    }

    Eigen::VectorXd actualWeights;
    if (weights.empty())
    {
        actualWeights = Eigen::VectorXd::Ones(rotations.size());
    }
    else
    {
        if (weights.size() != rotations.size())
        {
            throw std::invalid_argument("`weights` must have the same length as `rotations`.");
        }
        actualWeights = Eigen::Map<const Eigen::VectorXd>(weights.data(), weights.size());
        if ((actualWeights.array() < 0).any())
        {
            throw std::invalid_argument("`weights` must be non-negative.");
        }
    }

    // Convert quaternions to a 4xN matrix.
    // Each column represents a quaternion (w, x, y, z).
    Eigen::MatrixXd quatMatrix(4, rotations.size());
    for (size_t i = 0; i < rotations.size(); ++i)
    {
        quatMatrix.col(i) << rotations[i].w(), rotations[i].x(), rotations[i].y(), rotations[i].z();
    }

    // Apply weights to each column of the quaternion matrix transpose.
    // In Python, this is `weights * quat.T`.
    // Here, we effectively scale each row of quatMatrix.transpose() by the corresponding weight.
    // Or, we can use a diagonal matrix for weights: quatMatrix * actualWeights.asDiagonal() * quatMatrix.transpose()
    // However, a direct element-wise multiplication on the transposed matrix is also efficient.

    // Let's create a weighted version of the quatMatrix that mirrors the Python logic:
    // Python's `weights * quat.T` means each column of quat.T (which is a quaternion) is scaled by its weight.
    // Since quatMatrix is 4xN where columns are quaternions, to scale columns, we multiply by a diagonal matrix.
    Eigen::MatrixXd weightedQuatMatrix = quatMatrix * actualWeights.asDiagonal();

    // Calculate K = weightedQuatMatrix * quatMatrix.transpose()
    // This is equivalent to sum_{i=1 to N} (w_i * q_i * q_i^T)
    Eigen::Matrix4d K = weightedQuatMatrix * quatMatrix.transpose();

    // Compute eigenvalues and eigenvectors of K
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(K);

    // The eigenvector corresponding to the largest eigenvalue is the mean quaternion.
    // Eigen::SelfAdjointEigenSolver stores eigenvalues in increasing order,
    // so the largest eigenvalue corresponds to the last column (index 3) of the eigenvectors.
    Eigen::Vector4d meanQuatVec = es.eigenvectors().col(3);

    // Create the mean quaternion and normalize it to ensure it's a valid unit quaternion.
    Eigen::Quaterniond meanRotation(meanQuatVec(0), meanQuatVec(1), meanQuatVec(2), meanQuatVec(3));
    meanRotation.normalize();

    return meanRotation;
}

void waitTillReady(tf2_ros::Buffer &tf_buffer, int num_cameras) {
  while (ros::ok()) {
    int num_ready = 0;
    for (int i = 0; i < num_cameras; i++) {
      const int cameraId = i + 1;
      if (tf_buffer.canTransform("camera_" + std::to_string(cameraId),
                                 "aruco_marker_0_from_camera_" +
                                     std::to_string(cameraId),
                                 ros::Time(0))) {
        num_ready++;
      } else {
        ROS_WARN("Waiting for camera %d to be ready... (Waiting to be able to "
                 "transform from camera_%d to aruco_marker_0)",
                 cameraId, cameraId);
      }
    }

    if (num_ready == num_cameras)
      break;
    else {
      ROS_WARN("Waiting for all cameras to be ready...");
      ros::Duration(1.0).sleep();
    }
  }
}

class StateEstimator {
protected:
  tf2::Transform m0_to_m1;
  ros::Publisher m0_to_m1_pub;
  std::vector<double> t_x;
  std::vector<double> t_y;
  std::vector<double> t_z;
  std::vector<double> t_dist;
  std::vector<Eigen::Quaterniond> rotations;

public:
  StateEstimator(ros::NodeHandle &nh) {
    m0_to_m1.setIdentity();
    m0_to_m1_pub =
        nh.advertise<geometry_msgs::TransformStamped>("m0_to_m1", 10);
  }

  virtual void Computation() {}

public:
  void Process(std::vector<tf2::Transform> &transforms) {
    // Clear old lists for new batch
    t_x.clear();
    t_y.clear();
    t_z.clear();
    rotations.clear();

    for (const tf2::Transform &tf : transforms) {
      double r, p, y;
      auto origin = tf.getOrigin();
      auto rotation = tf.getRotation();

      auto eigen_rot = Eigen::Quaterniond(rotation.w(), rotation.x(),
                                                rotation.y(), rotation.z());
      t_x.push_back(origin.x());
      t_y.push_back(origin.y());
      t_z.push_back(origin.z());
      t_dist.push_back(origin.length());
      rotations.push_back(eigen_rot);
    }

    Computation();
  }
};

class AverageEstimator : public StateEstimator {
public:
  AverageEstimator(ros::NodeHandle &nh) : StateEstimator(nh) {}
  void Computation() override {
    double avg_x = std::accumulate(t_x.begin(), t_x.end(), 0.0) / t_x.size();
    double avg_y = std::accumulate(t_y.begin(), t_y.end(), 0.0) / t_y.size();
    double avg_z = std::accumulate(t_z.begin(), t_z.end(), 0.0) / t_z.size();

    Eigen::Quaterniond q = rotationMean(rotations);

    geometry_msgs::TransformStamped msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "aruco_marker_0";
    msg.child_frame_id = "aruco_marker_1";
    msg.transform.translation.x = avg_x;
    msg.transform.translation.y = avg_y;
    msg.transform.translation.z = avg_z;

    msg.transform.rotation.x = q.x();
    msg.transform.rotation.y = q.y();
    msg.transform.rotation.z = q.z();
    msg.transform.rotation.w = q.w();

    m0_to_m1_pub.publish(msg);
  }
};

int main(int argc, char **argv) {

  ros::init(argc, argv, "aruco_pose_estimator");
  ros::NodeHandle nh;
  ros::Rate rate(10);

  AverageEstimator state_estimator(nh);

  int num_cameras;
  nh.param("num_cameras", num_cameras, 3);

  tf2_ros::Buffer tf_buffer;
  tf2_ros::TransformListener tf_listener(tf_buffer);
  tf2_ros::TransformBroadcaster tf_br;

  waitTillReady(tf_buffer, num_cameras);
  ROS_INFO("All cameras are ready!");

  // now all cameras can see global frame
  std::vector<tf2::Transform> transforms;

  while (ros::ok()) {
    for (int i = 0; i < num_cameras; i++) {
      const int cameraId = i + 1;
      try {
        if (!tf_buffer.canTransform(
                "aruco_marker_1_from_camera_" + std::to_string(cameraId),
                "aruco_marker_0_from_camera_" + std::to_string(cameraId),
                ros::Time(0))) {
          ROS_WARN(
              "Waiting for camera %d to be ready... (Waiting to be able to "
              "transform from camera_%d to aruco_marker_0)",
              cameraId, cameraId);
          continue;
        }
        // try {
        geometry_msgs::TransformStamped m0_to_m1_msg =
            tf_buffer.lookupTransform(
                "aruco_marker_1_from_camera_" + std::to_string(cameraId),
                "aruco_marker_0_from_camera_" + std::to_string(cameraId),
                ros::Time(0));
        tf2::Transform m0_to_m1;
        transformStampedToTransform(m0_to_m1_msg, m0_to_m1);
        m0_to_m1_msg.child_frame_id =
            "aruco_marker_1_from_0_for_camera_" + std::to_string(cameraId);
        m0_to_m1_msg.header.frame_id = "aruco_marker_1_from_camera_" +
                                       std::to_string(cameraId);
        m0_to_m1_msg.header.stamp = ros::Time::now();
        tf_br.sendTransform(m0_to_m1_msg);
        transforms.push_back(m0_to_m1);
      } catch (const tf2::TransformException &ex) {
        ROS_WARN("Could not get transform for camera %d: %s", cameraId,
                 ex.what());
        continue;
      }
    }

    ros::spinOnce();
    // rate.sleep();
  }

  return 0;
}
