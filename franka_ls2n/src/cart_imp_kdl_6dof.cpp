// Copyright (c) 2023 Franka Robotics GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <franka_ls2n/cart_imp_kdl_6dof.hpp>
#include <franka_example_controllers/robot_utils.hpp>

#include <cassert>
#include <cmath>
#include <exception>
#include <string>
#include <mutex>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chaindynparam.hpp>

namespace franka_controllers {

controller_interface::InterfaceConfiguration
CartImpKDL6DoF::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
CartImpKDL6DoF::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
    config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return config;
}

controller_interface::return_type CartImpKDL6DoF::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& period) {
  updateJointStates();


// Convert joint position and velocity from Eigen vectors (q_, dq_) 
// to KDL::JntArray format required by KDL solvers like JntToCart and JntToJac.
// This step is needed before calling any KDL-based forward kinematics or Jacobian solver.
  KDL::JntArray q_kdl(num_joints), dq_kdl(num_joints);
  for (int i = 0; i < num_joints; ++i) {
    q_kdl(i) = q_(i);
    dq_kdl(i) = dq_(i);
  }

  KDL::Frame ee_frame;// to compute the end effector pose for the franka robot
  fk_solver_->JntToCart(q_kdl, ee_frame);

  KDL::Jacobian J(num_joints);// jacobian needed to compute cartesian velocity to convert wrench to joint torque
  jac_solver_->JntToJac(q_kdl, J);

  KDL::Frame x_d = initial_ee_pose_;// >Desired pose logic, we are defining x_d as relative change to the robot initial pose

  if (pose_received_) {
    geometry_msgs::msg::Pose pose_copy;
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      pose_copy = latest_pose_;
    }

    double scale_pos = 1.0;
    double scale_rot = 1.0;

    KDL::Vector delta_pos(
        (pose_copy.position.x - initial_virtuose_pose_.position.x) * scale_pos,
        (pose_copy.position.y - initial_virtuose_pose_.position.y) * scale_pos,
        (pose_copy.position.z - initial_virtuose_pose_.position.z) * scale_pos);

    x_d.p = initial_ee_pose_.p + delta_pos;// robot initial pose + displacement of haptic device, it is like taking the initial pose and add the haptic movement to reach the target,whenever i move the haptic device with my hand forward the franka should follow its own starting point by the same amount(or scaled in this project we used scale_pos of 0.5)

    KDL::Rotation R_virtuose = KDL::Rotation::Quaternion( // used to get the orientaion of the franka robot
        pose_copy.orientation.x,
        pose_copy.orientation.y,
        pose_copy.orientation.z,
        pose_copy.orientation.w);

    KDL::Rotation delta_R_virtuose = initial_R_virtuose_.Inverse() * R_virtuose;// relative rotation between the initial haptic orientation and the current haptic orientation.how much has the haptic device rotated from the starting pose 

    x_d.M = initial_ee_pose_.M * delta_R_virtuose;//kdl find the relative oriantation when we give it in this format. In reality we cannot compute it directly like this 
  }

  KDL::Vector pos_error = x_d.p - ee_frame.p;

  KDL::Rotation R_err = x_d.M * ee_frame.M.Inverse();
  KDL::Vector rot_axis;
  double angle = R_err.GetRotAngle(rot_axis);
  KDL::Vector rot_error = rot_axis * angle;

  Eigen::Matrix<double, 6, 1> x_error;
  x_error.head<3>() = Eigen::Vector3d(pos_error[0], pos_error[1], pos_error[2]);
  x_error.tail<3>() = Eigen::Vector3d(rot_error[0], rot_error[1], rot_error[2]);

  Eigen::VectorXd v_cart = J.data * dq_;
  Eigen::Matrix<double, 6, 1> x_dot;
  x_dot.head<3>() = v_cart.head<3>();
  x_dot.tail<3>() = v_cart.tail<3>();

  const double alpha = 0.05;
  x_dot_filtered_ = alpha * x_dot + (1.0 - alpha) * x_dot_filtered_;

  Eigen::Matrix<double, 6, 6> K_x = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 6> D_x = Eigen::Matrix<double, 6, 6>::Zero();

  Eigen::Vector3d kp_lin(2000.0, 2000.0, 3000.0);  
  Eigen::Vector3d kd_lin(150.0, 150.0, 200.0);
  Eigen::Vector3d kp_ang(100.0, 100.0, 100.0);
  Eigen::Vector3d kd_ang(10.0, 10.0, 10.0);

  K_x.block<3,3>(0,0) = kp_lin.asDiagonal();
  K_x.block<3,3>(3,3) = kp_ang.asDiagonal();

  D_x.block<3,3>(0,0) = kd_lin.asDiagonal();
  D_x.block<3,3>(3,3) = kd_ang.asDiagonal();

  Eigen::Matrix<double, 6, 1> wrench = K_x * x_error - D_x * x_dot_filtered_;

  Eigen::VectorXd tau = J.data.transpose() * wrench;

  for (int i = 0; i < num_joints; ++i) {
    double clamped_tau = std::clamp(tau(i), -20.0, 20.0);
    command_interfaces_[i].set_value(clamped_tau);
  }

  return controller_interface::return_type::OK;
}

CallbackReturn CartImpKDL6DoF::on_init() {
  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartImpKDL6DoF::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
  auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
  if (k_gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_gains parameter not set");
    return CallbackReturn::FAILURE;
  }
  if (k_gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_gains should be of size %d but is of size %ld",
                 num_joints, k_gains.size());
    return CallbackReturn::FAILURE;
  }
  if (d_gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "d_gains parameter not set");
    return CallbackReturn::FAILURE;
  }
  if (d_gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "d_gains should be of size %d but is of size %ld",
                 num_joints, d_gains.size());
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < num_joints; ++i) {
    d_gains_(i) = d_gains.at(i);
    k_gains_(i) = k_gains.at(i);
  }
  dq_filtered_.setZero();

  auto parameters_client =
      std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  arm_id_ = robot_utils::getRobotNameFromDescription(robot_description_, get_node()->get_logger());

  return CallbackReturn::SUCCESS;
}

CallbackReturn CartImpKDL6DoF::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  updateJointStates();
  dq_filtered_.setZero();
  x_dot_filtered_.setZero();
  initial_q_ = q_;
  elapsed_time_ = 0.0;

  KDL::Tree kdl_tree;
  if (!kdl_parser::treeFromString(robot_description_, kdl_tree)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse URDF to KDL tree");
    return CallbackReturn::FAILURE;
  }

  if (!kdl_tree.getChain(arm_id_ + "_link0", arm_id_ + "_link8", kdl_chain_)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to extract KDL chain from base to EE");
    return CallbackReturn::FAILURE;
  }

  fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(kdl_chain_);
  jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(kdl_chain_);
  dyn_solver_ = std::make_unique<KDL::ChainDynParam>(kdl_chain_, KDL::Vector(0, 0, -9.81));

  KDL::JntArray q_kdl(num_joints);
  for (int i = 0; i < num_joints; ++i) {
    q_kdl(i) = q_(i);
  }
  fk_solver_->JntToCart(q_kdl, initial_ee_pose_);

  pose_sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/franka/pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (!initial_virtuose_pose_stored_) {
          initial_virtuose_pose_ = msg->pose;
          initial_R_virtuose_ = KDL::Rotation::Quaternion(
              initial_virtuose_pose_.orientation.x,
              initial_virtuose_pose_.orientation.y,
              initial_virtuose_pose_.orientation.z,
              initial_virtuose_pose_.orientation.w);
          initial_virtuose_pose_stored_ = true;
          RCLCPP_INFO(get_node()->get_logger(), "Stored initial Virtuose pose.");
        }
        latest_pose_ = msg->pose;
        pose_received_ = true;
      });

  return CallbackReturn::SUCCESS;
}

void CartImpKDL6DoF::updateJointStates() {
  for (auto i = 0; i < num_joints; ++i) {
    const auto& position_interface = state_interfaces_.at(2 * i);
    const auto& velocity_interface = state_interfaces_.at(2 * i + 1);

    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");

    q_(i) = position_interface.get_value();// used to take position which will be used in loop starting at line 68 from ROS2 control logic also laer used for fk and jacobians 
    dq_(i) = velocity_interface.get_value();// used to take velocity which will be used in loop starting at line 68 from ROS2 control logic also laer used for fk and jacobians
  }
}

}  // namespace franka_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_controllers::CartImpKDL6DoF,
                       controller_interface::ControllerInterface)
