#pragma once

// ================================================================
//  cart_imp_4dof.hpp
//
//  Loi de commande :
//    tau = J^T * [ K*(X_des - X) - D*(J*dq) ]
//
//  Commande depuis le terminal :
//    ros2 topic pub --times 1 /interface_state sensor_msgs/msg/JointState 
//      "{position: [dz, drx, dry, drz]}"
//
//    position[0] = delta Z   dans le repère de l'OUTIL (m)
//    position[1] = delta Rx  dans le repère de l'OUTIL (rad)
//    position[2] = delta Ry  dans le repère de l'OUTIL (rad)
//    position[3] = delta Rz  dans le repère de l'OUTIL (rad)
//
//  Exemples :
//    Avancer de 2 cm selon l'axe Z outil :
//      "{position: [0.02]}"
//    Tourner de 0.2 rad autour de Y outil :
//      "{position: [0.0, 0.0, 0.2, 0.0]}"
//
// ================================================================

#include <mutex>
#include <string>
#include <chrono>
#include <vector>
#include <Eigen/Eigen>
#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp" // Required for external RViz Python script

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_controllers {

class CartImp4DoF : public controller_interface::ControllerInterface {
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;

private:
  // Kinematics and error computation
  void updateJointStates();
  Eigen::Affine3d            getForwardKinematics(const Eigen::Matrix<double,7,1>& q);
  Eigen::Matrix<double,6,7>  getJacobian         (const Eigen::Matrix<double,7,1>& q);
  Eigen::Matrix<double,6,1>  poseError           (const Eigen::Affine3d& desired,
                                                  const Eigen::Affine3d& current);

  // ROS Callbacks
  void interfaceStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void imuCallback           (const sensor_msgs::msg::Imu::SharedPtr msg);

  // ROS Infrastructure
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_cmd_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr        sub_imu_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tcp_pose_;

  std::string robot_type_;
  const int   num_joints = 7;

  // Joint states
  Eigen::Matrix<double,7,1> q_;
  Eigen::Matrix<double,7,1> dq_;
  Eigen::Matrix<double,7,1> q_nullspace_;  // Rest configuration for null-space control

  // Cartesian targets
  Eigen::Affine3d desired_pose_;
  Eigen::Affine3d pose_des_init_;          // Base reference pose captured at initialization

  // Impedance gains
  Eigen::Matrix<double,6,6> K_;            // Cartesian stiffness
  Eigen::Matrix<double,6,6> D_;            // Cartesian damping

  // Null-space gains
  const double k_ns_ = 15.0;
  const double d_ns_ = 2.0 * std::sqrt(k_ns_);

  // Initialization and lifecycle
  bool initialized_  = false;
  int  init_counter_ = 0;
  const int wait_cycles_ = 1000;

  // Thread safety
  std::mutex cmd_mutex_;
  bool       has_cmd_ = false;

  // Teleoperation inputs (Joystick translation)
  double cmd_dx_ {0.0};
  double cmd_dy_ {0.0};
  double cmd_dz_ {0.0};

  // Teleoperation inputs (IMU orientation)
  bool               imu_initialized_ = false;
  Eigen::Quaterniond q_imu_init_;
  Eigen::Quaterniond active_dq_ {Eigen::Quaterniond::Identity()};

  // Signal processing
  Eigen::Matrix<double,6,1> Xdot_filtered_;
};

}  // namespace franka_controllers