// ================================================================
//  cart_imp_4dof.cpp
//
//  Loi d'impédance cartésienne :
//    tau = J^T * [ K*(X_des - X_cur) - D*(J*dq) ]
//
//  Mouvement relatif :
//    desired_pose = desired_pose + delta  (appliqué une fois par commande)
//    Le robot se déplace puis reste immobile sur la nouvelle cible.
//
//  Repère des commandes : repère de l'OUTIL
//    - translation selon l'axe Z de l'outil
//    - rotations autour des axes X, Y, Z de l'outil
//
// NE PAS OUBLIER ces lignes dans le terminal la première fois pour avoir Gazebo :
// export QT _X11_NO_MITSHM=1
// export LIBGL_ALWAYS_SOFTWARE=1

// ================================================================

#include <franka_ls2n/cart_imp_4dof.hpp>
#include <Eigen/Geometry>
#include "pluginlib/class_list_macros.hpp"
#include <franka_ls2n/kinematics.hpp>
#include <franka_ls2n/pseudo_inversion.hpp>

namespace franka_controllers {

// ================================================================
// 6D CARTESIAN ERROR COMPUTATION
// ================================================================
Eigen::Matrix<double,6,1> CartImp4DoF::poseError(
    const Eigen::Affine3d& desired,
    const Eigen::Affine3d& current) {

  Eigen::Matrix<double,6,1> err;
  err.head(3) = desired.translation() - current.translation();

  Eigen::Quaterniond q_des(desired.linear());
  Eigen::Quaterniond q_cur(current.linear());

  if (q_des.coeffs().dot(q_cur.coeffs()) < 0.0) {
    q_cur.coeffs() << -q_cur.coeffs();
  }

  Eigen::Quaterniond q_err = q_des * q_cur.inverse();
  q_err.normalize();

  Eigen::AngleAxisd angle_axis(q_err);
  double angle = angle_axis.angle();
  Eigen::Vector3d rot_axis = angle_axis.axis();

  err.tail(3) = rot_axis * angle;

  return err;
}

// ================================================================
// LIFECYCLE MANAGEMENT
// ================================================================
CallbackReturn CartImp4DoF::on_init() {
  auto_declare<std::string>("robot_type", "fr3");
  auto_declare<std::vector<double>>("cartesian_stiffness", {});
  auto_declare<std::vector<double>>("cartesian_damping",   {});
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
CartImp4DoF::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration c;
  c.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; i++)
    c.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/effort");
  return c;
}

controller_interface::InterfaceConfiguration
CartImp4DoF::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration c;
  c.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; i++) {
    c.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/position");
    c.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return c;
}

CallbackReturn CartImp4DoF::on_configure(const rclcpp_lifecycle::State&) {
  robot_type_ = get_node()->get_parameter("robot_type").as_string();

  auto k = get_node()->get_parameter("cartesian_stiffness").as_double_array();
  auto d = get_node()->get_parameter("cartesian_damping").as_double_array();
  K_.setZero(); D_.setZero();
  for (int i = 0; i < 6; i++) { K_(i,i) = k[i]; D_(i,i) = d[i]; }

  sub_cmd_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
      "/interface_state", 10,
      std::bind(&CartImp4DoF::interfaceStateCallback, this, std::placeholders::_1));

  sub_imu_ = get_node()->create_subscription<sensor_msgs::msg::Imu>(
      "/imu", 10,
      std::bind(&CartImp4DoF::imuCallback, this, std::placeholders::_1));

  // Publisher for real-time telemetry (Used by RViz Python script)
  pub_tcp_pose_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/franka_tcp_pose", 10);

  RCLCPP_INFO(get_node()->get_logger(), "Configured — Robot: %s", robot_type_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartImp4DoF::on_activate(const rclcpp_lifecycle::State&) {
  initialized_  = false;
  init_counter_ = 0;
  has_cmd_      = false;
  imu_initialized_ = false;

  cmd_dx_ = 0.0;
  cmd_dy_ = 0.0;
  cmd_dz_ = 0.0;
  active_dq_ = Eigen::Quaterniond::Identity();
 
  q_.setZero(); 
  dq_.setZero();
  Xdot_filtered_.setZero();
 
  RCLCPP_INFO(get_node()->get_logger(), "Activated — Stabilizing (%d cycles)...", wait_cycles_);
  return CallbackReturn::SUCCESS;
}

// ================================================================
// REAL-TIME CONTROL LOOP (1000 Hz)
// ================================================================
controller_interface::return_type CartImp4DoF::update(
    const rclcpp::Time&, const rclcpp::Duration&) {

  updateJointStates();

  // ---- INITIALIZATION PHASE -----------------------------------
  if (!initialized_) {
    for (int i = 0; i < num_joints; i++)
      command_interfaces_[i].set_value(0.0);

    if (++init_counter_ > wait_cycles_ && q_.norm() > 0.01) {
      desired_pose_  = getForwardKinematics(q_);
      pose_des_init_ = desired_pose_;
      q_nullspace_   = q_;
      initialized_   = true;
      
      RCLCPP_INFO(get_node()->get_logger(), "INITIALIZED — Base Pose Stored.");
    }
    return controller_interface::return_type::OK;
  }

  // ---- COMMAND INTERPRETATION -----------------------------------
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);

    if (has_cmd_) {
      Eigen::Vector3d base_x = Eigen::Vector3d::UnitX();
      Eigen::Vector3d base_y = Eigen::Vector3d::UnitY();
      
      // Z-axis locked to the initial tool reference for depth control
      Eigen::Vector3d z_outil_init = pose_des_init_.linear().col(2);

      desired_pose_.translation() = pose_des_init_.translation() 
                                    + cmd_dx_ * base_x
                                    + cmd_dy_ * base_y
                                    - cmd_dz_ * z_outil_init;

      Eigen::Quaterniond q_init(pose_des_init_.linear());
      desired_pose_.linear() = (q_init * active_dq_).normalized().toRotationMatrix();

      has_cmd_ = false;
    }
  }

  // ---- CARTESIAN IMPEDANCE CONTROL LAW -------------------------
  Eigen::Affine3d            X_cur = getForwardKinematics(q_);
  Eigen::Matrix<double,6,7>  J     = getJacobian(q_);

  Eigen::Matrix<double,6,1> error = poseError(desired_pose_, X_cur);
  Eigen::Matrix<double,6,1> Xdot = J * dq_;

  const double alpha = 0.02;
  Xdot_filtered_ = alpha * Xdot + (1.0 - alpha) * Xdot_filtered_;

  // Impedance torque computation
  Eigen::VectorXd tau = J.transpose() * (K_ * error - D_ * Xdot_filtered_);

  // Null-space projection stabilization
  Eigen::MatrixXd J_pinv;
  franka_controllers::pseudoInverse(J.transpose(), J_pinv, true); 
  
  Eigen::MatrixXd null_P = Eigen::MatrixXd::Identity(7,7) - J.transpose() * J_pinv;
  Eigen::VectorXd tau_null = null_P * (k_ns_ * (q_nullspace_ - q_) - d_ns_ * dq_);

  tau += tau_null;

  // ---- TELEMETRY FEEDBACK FOR EXTERNAL RVIZ SCRIPT -------------
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = get_node()->now();
  pose_msg.header.frame_id = robot_type_ + "_link0";
  
  pose_msg.pose.position.x = X_cur.translation().x();
  pose_msg.pose.position.y = X_cur.translation().y();
  pose_msg.pose.position.z = X_cur.translation().z();
  
  Eigen::Quaterniond q_msg(X_cur.linear());
  pose_msg.pose.orientation.x = q_msg.x();
  pose_msg.pose.orientation.y = q_msg.y();
  pose_msg.pose.orientation.z = q_msg.z();
  pose_msg.pose.orientation.w = q_msg.w();
  
  pub_tcp_pose_->publish(pose_msg);

  // ---- TORQUE COMMAND DISPATCH (Safety Saturation ±20 Nm) ------
  for (int i = 0; i < num_joints; i++) {
    double tau_cmd = std::max(-20.0, std::min(20.0, tau(i)));
    command_interfaces_[i].set_value(tau_cmd);
  }

  return controller_interface::return_type::OK;
}

// ================================================================
// JOINT DATA ACQUISITION
// ================================================================
void CartImp4DoF::updateJointStates() {
  for (int i = 0; i < num_joints; i++) {
    q_ (i) = state_interfaces_[2*i  ].get_value();
    dq_(i) = state_interfaces_[2*i+1].get_value();
  }
}

// ================================================================
// INTERFACE STATE CALLBACK (JOYSTICK)
// ================================================================
void CartImp4DoF::interfaceStateCallback(
    const sensor_msgs::msg::JointState::SharedPtr msg) {

  if (!initialized_ || msg->position.empty()) return;
  std::lock_guard<std::mutex> lock(cmd_mutex_);

  // Instant emergency reset execution
  if (!msg->name.empty() && msg->name[0] == "RESET") {
    desired_pose_ = pose_des_init_;
    cmd_dx_ = 0.0;
    cmd_dy_ = 0.0;
    cmd_dz_ = 0.0;
    active_dq_ = Eigen::Quaterniond::Identity();
    imu_initialized_ = false;
    has_cmd_ = true;
    RCLCPP_INFO(get_node()->get_logger(), "Emergency Reset Executed");
    return;
  }

  if (has_cmd_) return;

  cmd_dz_ = msg->position[0]; 
  
  if (msg->position.size() > 2) {
    cmd_dx_ = msg->position[1]; 
    cmd_dy_ = msg->position[2]; 
  } else {
    cmd_dx_ = 0.0;
    cmd_dy_ = 0.0;
  }

  has_cmd_ = true;
}

// ================================================================
// INERTIAL SENSOR CALLBACK (IMU)
// ================================================================
void CartImp4DoF::imuCallback(
    const sensor_msgs::msg::Imu::SharedPtr msg) {

  if (!initialized_) return;
  std::lock_guard<std::mutex> lock(cmd_mutex_);

  // Raw IMU quaternion extraction
  Eigen::Quaterniond q_imu_raw(
      msg->orientation.w, msg->orientation.x, 
      msg->orientation.y, msg->orientation.z
  );
  q_imu_raw.normalize();

  // Initial zero-reference snapshot capture
  if (!imu_initialized_) {
      q_imu_init_ = q_imu_raw;
      imu_initialized_ = true;
      RCLCPP_INFO(get_node()->get_logger(), "IMU Zero Reference Frame Registered.");
      return; 
  }

  // Relative rotation calculation inside sensor frame
  Eigen::Quaterniond q_delta_imu = q_imu_init_.inverse() * q_imu_raw;
  q_delta_imu.normalize();

  // Framework mapping matrix (IMU Frame -> Franka Tool Frame)
  // Corrects the native 45° Z shift and -90° X flip
  Eigen::Quaterniond q_offset = 
      Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ())) *
      Eigen::Quaterniond(Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitX()));

  // Transform IMU delta rotation to Robot Frame
  active_dq_ = q_offset * q_delta_imu * q_offset.inverse();
  active_dq_.normalize();
  
  has_cmd_ = true; 
}

}  // namespace franka_controllers

PLUGINLIB_EXPORT_CLASS(
    franka_controllers::CartImp4DoF,
    controller_interface::ControllerInterface)