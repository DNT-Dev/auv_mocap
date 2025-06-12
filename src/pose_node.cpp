#include "geometry_msgs/TransformStamped.h"
#include "mocap/utils.hpp"
#include "ros/init.h"
#include "ros/node_handle.h"
#include "ros/publisher.h"
#include "ros/time.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include <Eigen/Dense>    // For Matrix, Vector, SVD
#include <Eigen/Geometry> // For Quaternion, AngleAxis
#include <numeric>
#include <ros/ros.h>
#include <stdexcept>
#include <string>
#include <tf2/LinearMath/Transform.h>
#include <thread>
#include <vector>


Eigen::Quaterniond rotationMean(
    const std::vector<Eigen::Quaterniond>& rotations,
    const std::vector<double>& weights = std::vector<double>()) {

  if (rotations.empty()) {
    throw std::invalid_argument("Mean of an empty rotation set is undefined.");
  }

  // Step 1: Handle weights
  Eigen::VectorXd actualWeights;
  if (weights.empty()) {
    actualWeights = Eigen::VectorXd::Ones(rotations.size());
  } else {
    if (weights.size() != rotations.size()) {
      throw std::invalid_argument("`weights` must match the number of rotations.");
    }
    actualWeights = Eigen::Map<const Eigen::VectorXd>(weights.data(), weights.size());
    if ((actualWeights.array() < 0).any()) {
      throw std::invalid_argument("`weights` must be non-negative.");
    }
  }

  // Step 2: Build 4xN matrix with each quaternion as a column: [w, x, y, z]
  Eigen::MatrixXd quatMatrix(4, rotations.size());
  for (size_t i = 0; i < rotations.size(); ++i) {
    Eigen::Quaterniond q = rotations[i].normalized();
    // Ensure quaternions lie in the same hemisphere
    if (q.w() < 0) q.coeffs() *= -1;
    quatMatrix.col(i) << q.w(), q.x(), q.y(), q.z();
  }

  // Step 3: Compute weighted outer product matrix K = Q * W * Q^T
  Eigen::MatrixXd weightedQuatMatrix = quatMatrix * actualWeights.asDiagonal();
  Eigen::Matrix4d K = weightedQuatMatrix * quatMatrix.transpose();

  // Step 4: Eigen decomposition
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(K);
  if (es.info() != Eigen::Success) {
    throw std::runtime_error("Eigen decomposition failed.");
  }

  // Step 5: Extract dominant eigenvector (last column) as mean quaternion
  Eigen::Vector4d meanQuatVec = es.eigenvectors().col(3);
  Eigen::Quaterniond meanRotation(meanQuatVec(1), meanQuatVec(2),
                                  meanQuatVec(3), meanQuatVec(0));
  return meanRotation.normalized();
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
  std::vector<std::tuple<double, double, double>> translations;
  std::vector<Eigen::Quaterniond> rotations;

public:
  StateEstimator(ros::NodeHandle &nh) {
    m0_to_m1.setIdentity();
    m0_to_m1_pub =
        nh.advertise<geometry_msgs::TransformStamped>("m0_to_m1", 10);
  }

  virtual void Computation() {}

  void AddTransform(
      const tf2::Transform &transform) {
    m0_to_m1 = transform;
    translations.emplace_back(
        transform.getOrigin().x(), transform.getOrigin().y(),
        transform.getOrigin().z());
    rotations.emplace_back(transform.getRotation().w(),
                           transform.getRotation().x(),
                           transform.getRotation().y(),
                           transform.getRotation().z());
  }
};

class AverageEstimator : public StateEstimator {
public:
  AverageEstimator(ros::NodeHandle &nh) : StateEstimator(nh) {}
  void Computation() override {
    if (translations.empty() || rotations.empty()) {
      ROS_WARN("No transforms received yet, skipping computation.");
      return;
    }
    double avg_x =
        std::accumulate(
            translations.begin(), translations.end(), 0.0,
            [](double sum, const auto &t) { return sum + std::get<0>(t); }) /
        translations.size();
    double avg_y =
        std::accumulate(
            translations.begin(), translations.end(), 0.0,
            [](double sum, const auto &t) { return sum + std::get<1>(t); }) /
        translations.size();
    double avg_z =
        std::accumulate(
            translations.begin(), translations.end(), 0.0,
            [](double sum, const auto &t) { return sum + std::get<2>(t); }) /
        translations.size();

    Eigen::Quaterniond q = rotationMean(rotations);

    geometry_msgs::TransformStamped msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "aruco_marker_1_from_0_for_all_cameras";
    msg.child_frame_id = "world";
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

  std::thread computation_thread(
      [&state_estimator]() {
        ros::Rate rate(10);
        while (ros::ok()) {
          state_estimator.Computation();
          rate.sleep();
        }
      });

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
        m0_to_m1_msg.header.frame_id =
            "aruco_marker_1_from_camera_" + std::to_string(cameraId);
        m0_to_m1_msg.header.stamp = ros::Time::now();
        tf_br.sendTransform(m0_to_m1_msg);
        state_estimator.AddTransform(m0_to_m1);
      } catch (const tf2::TransformException &ex) {
        ROS_WARN("Could not get transform for camera %d: %s", cameraId,
                 ex.what());
        continue;
      }
    }
    ros::spinOnce();
  }

  computation_thread.join();

  return 0;
}
