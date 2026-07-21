// ================================================================
//  cart_imp_6dof.cpp
//
//  Loi d'impédance cartésienne appliquée à la POINTE DE L'OUTIL
//  (caméra laparoscopique), avec verticalisation et pivot RCM.
// ================================================================

#include <franka_ls2n/cart_imp_6dof.hpp>
#include <Eigen/Geometry>
#include "pluginlib/class_list_macros.hpp"
#include <franka_ls2n/kinematics_6dof.hpp>

namespace franka_controllers {

// ================================================================
// 6D CARTESIAN ERROR COMPUTATION
// ================================================================
Eigen::Matrix<double,6,1> CartImp6DoF::poseError(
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
  err.tail(3) = angle_axis.axis() * angle_axis.angle();

  return err;
}

// Rate-limits a pose reference: moves "current" toward "target" by at most
// max_trans_step (translation) and max_angle_step (rotation, shortest-path
// angle-axis) per call — smooths abrupt reference jumps (e.g. a large IMU
// rotation, amplified by the RCM lever arm into a big position swing) before
// they reach the impedance law, so the real trajectory doesn't lag behind
// and drift off the RCM constraint mid-motion. Ported from cart_imp_6dof_needle.
Eigen::Affine3d CartImp6DoF::rateLimitPose(
    const Eigen::Affine3d& current, const Eigen::Affine3d& target,
    double max_trans_step, double max_angle_step) {

  Eigen::Affine3d result;

  // --- Translation: linear interpolation, capped at max_trans_step per cycle ---
  Eigen::Vector3d delta_pos = target.translation() - current.translation();
  double dist = delta_pos.norm();
  if (dist <= max_trans_step || dist < 1e-9) {
    result.translation() = target.translation();
  } else {
    result.translation() = current.translation() + delta_pos * (max_trans_step / dist);
  }

  // --- Orientation: angle-axis interpolation, capped at max_angle_step per cycle ---
  Eigen::Quaterniond q_current(current.linear());
  Eigen::Quaterniond q_target(target.linear());

  Eigen::Quaterniond delta_q = q_current.inverse() * q_target;
  delta_q.normalize();

  Eigen::AngleAxisd delta_aa(delta_q);
  if (delta_aa.angle() > M_PI) {
    delta_aa.angle() = 2.0 * M_PI - delta_aa.angle();
    delta_aa.axis() = -delta_aa.axis();
  }

  if (delta_aa.angle() <= max_angle_step || delta_aa.angle() < 1e-9) {
    result.linear() = target.linear();
  } else {
    double scale = max_angle_step / delta_aa.angle();
    Eigen::Quaterniond limited_delta(Eigen::AngleAxisd(delta_aa.angle() * scale, delta_aa.axis()));
    result.linear() = (q_current * limited_delta).normalized().toRotationMatrix();
  }

  return result;
}

// ================================================================
// LIFECYCLE MANAGEMENT
// ================================================================
CallbackReturn CartImp6DoF::on_init() {
  auto_declare<std::string>("robot_type", "fr3");
  auto_declare<std::vector<double>>("cartesian_stiffness", {});
  auto_declare<std::vector<double>>("cartesian_damping",   {});
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
CartImp6DoF::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration c;
  c.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; i++)
    c.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/effort");
  return c;
}

controller_interface::InterfaceConfiguration
CartImp6DoF::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration c;
  c.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; i++) {
    c.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/position");
    c.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/velocity");
  }
  return c;
}

CallbackReturn CartImp6DoF::on_configure(const rclcpp_lifecycle::State&) {
  robot_type_ = get_node()->get_parameter("robot_type").as_string();

  auto k = get_node()->get_parameter("cartesian_stiffness").as_double_array();
  auto d = get_node()->get_parameter("cartesian_damping").as_double_array();
  K_.setZero(); D_.setZero();
  for (int i = 0; i < 6; i++) { K_(i,i) = k[i]; D_(i,i) = d[i]; }

  // Fixed flange -> camera-tip transform (pitch about local Y, then
  // translate the full tool length along the rotated Z axis).
  Eigen::Matrix3d R_tool = Eigen::AngleAxisd(tool_angle_, Eigen::Vector3d::UnitY()).toRotationMatrix();
  T_tool_.setIdentity();
  T_tool_.linear()      = R_tool;
  T_tool_.translation() = R_tool * Eigen::Vector3d(0.0, 0.0, tool_length_);

  sub_cmd_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
      "/interface_state", 10,
      std::bind(&CartImp6DoF::interfaceStateCallback, this, std::placeholders::_1));

  sub_imu_ = get_node()->create_subscription<sensor_msgs::msg::Imu>(
      "/imu", 10,
      std::bind(&CartImp6DoF::imuCallback, this, std::placeholders::_1));

  // Publisher for real-time telemetry (Used by RViz Python script).
  // NOTE: still publishes the FLANGE pose, unchanged — the camera
  // visualizer node computes the tool offset independently.
  pub_tcp_pose_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/franka_tcp_pose", 10);

  // Real (measured) TOOL TIP pose — includes the camera offset, unlike
  // /franka_tcp_pose (flange only). For any node that needs where the tip
  // actually is, e.g. the haptic virtual wall.
  pub_tip_pose_ = get_node()->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/franka_tip_pose", 10);

  // RCM point, for RViz visualization (only meaningful once captured,
  // right after verticalization completes).
  pub_rcm_position_ = get_node()->create_publisher<geometry_msgs::msg::PointStamped>(
      "/franka_rcm_position", 10);

  RCLCPP_INFO(get_node()->get_logger(), "Configured — Robot: %s", robot_type_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartImp6DoF::on_activate(const rclcpp_lifecycle::State&) {
  initialized_  = false;
  init_counter_ = 0;
  imu_initialized_ = false;
  phase_        = OperationPhase::VERTICALIZING;
  vert_t_       = 0.0;
  joystick_active_ = false;
  cmd_dz_at_rcm_capture_ = 0.0;
  rcm_ref_depth_ = rcm_ref_depth_initial_;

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
controller_interface::return_type CartImp6DoF::update(
    const rclcpp::Time&, const rclcpp::Duration& period) {

  updateJointStates();

  // ---- INITIALIZATION PHASE -----------------------------------
  if (!initialized_) {
    for (int i = 0; i < num_joints; i++)
      command_interfaces_[i].set_value(0.0);

    if (++init_counter_ > wait_cycles_ && q_.norm() > 0.01) {
      KinematicsResult tip_init = computeTipKinematics(q_);
      desired_pose_  = tip_init.pose;
      delta_pose_d_  = tip_init.pose;
      pose_des_init_ = tip_init.pose;
      q_nullspace_   = q_;
      initialized_   = true;

      // Verticalization starts automatically, in place: position stays
      // fixed, orientation slerps to align the tip's Z axis with world -Z.
      q_vert_start_ = Eigen::Quaterniond(tip_init.pose.linear());
      Eigen::Vector3d z_cur = tip_init.pose.linear().col(2);
      Eigen::Vector3d z_target(0.0, 0.0, -1.0);
      Eigen::Vector3d axis = z_cur.cross(z_target);
      double s = axis.norm();
      double c = z_cur.dot(z_target);
      Eigen::Quaterniond q_delta;
      if (s < 1e-9) {
        q_delta = (c > 0.0) ? Eigen::Quaterniond::Identity()
                             : Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, z_cur.unitOrthogonal()));
      } else {
        axis /= s;
        double angle = std::atan2(s, c);
        q_delta = Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis));
      }
      q_vert_target_ = (q_delta * q_vert_start_).normalized();
      vert_t_ = 0.0;
      phase_  = OperationPhase::VERTICALIZING;

      RCLCPP_INFO(get_node()->get_logger(), "INITIALIZED — starting automatic verticalization.");
    }
    return controller_interface::return_type::OK;
  }

  const double dt = period.seconds() > 0.0 ? period.seconds() : 0.001;

  // ---- VERTICALIZATION (automatic, in place — position fixed) --------
  if (phase_ == OperationPhase::VERTICALIZING) {
    vert_t_ += dt;
    double s = std::min(1.0, vert_t_ / vert_duration_);

    Eigen::Quaterniond q_interp = q_vert_start_.slerp(s, q_vert_target_);
    desired_pose_.linear() = q_interp.toRotationMatrix();
    // desired_pose_.translation() intentionally left untouched: no RCM
    // exists yet, so the tip simply reorients about its own position.

    if (s >= 1.0) {
      // RCM depth (Z) and the ODrive reference at this instant, captured
      // right after verticalization — independent of any later Z movement.
      KinematicsResult tip_now = computeTipKinematics(q_);
      Eigen::Vector3d z0_capture = tip_now.pose.linear().col(2);
      rcm_position_ = tip_now.pose.translation() + rcm_ref_depth_ * z0_capture;
      cmd_dz_at_rcm_capture_ = cmd_dz_;

      pose_des_init_ = desired_pose_;   // vertical orientation reference for positioning mode
      pose_home_     = desired_pose_;   // immutable snapshot — what Reset always restores

      phase_ = OperationPhase::TELEOP;
      debug_counter_ = 0;
      RCLCPP_INFO(get_node()->get_logger(),
          "[RCM CAPTURE] tip=(%.4f,%.4f,%.4f) z0=(%.4f,%.4f,%.4f) rcm=(%.4f,%.4f,%.4f) cmd_dz_at_capture=%.4f",
          tip_now.pose.translation().x(), tip_now.pose.translation().y(), tip_now.pose.translation().z(),
          z0_capture.x(), z0_capture.y(), z0_capture.z(),
          rcm_position_.x(), rcm_position_.y(), rcm_position_.z(),
          cmd_dz_at_rcm_capture_);
    }
  }

  // ---- TELEOP: evaluated every cycle, no one-shot transition or lock ---
  if (phase_ == OperationPhase::TELEOP) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);

    // Both branches are expressed relative to the SAME reference (the
    // ODrive reading right when verticalization ended), so the two modes
    // agree exactly at depth_delta == 0 — no jump when Button D toggles.
    double depth_delta = cmd_dz_ - cmd_dz_at_rcm_capture_;

    if (joystick_active_) {
      // Positioning mode (Button D held): direct joystick control, camera
      // stays vertical (IMU intentionally ignored here), RCM's X,Y is
      // continuously re-synced to the tip's current X,Y.
      Eigen::Vector3d base_x = Eigen::Vector3d::UnitX();
      Eigen::Vector3d base_y = Eigen::Vector3d::UnitY();
      Eigen::Vector3d z0 = pose_des_init_.linear().col(2);

      desired_pose_.translation() = pose_des_init_.translation()
                                    + cmd_dx_ * base_x
                                    + cmd_dy_ * base_y
                                    - depth_delta * z0;
      desired_pose_.linear() = pose_des_init_.linear();

      rcm_position_.x() = desired_pose_.translation().x();
      rcm_position_.y() = desired_pose_.translation().y();
    } else {
      // RCM mode (Button D released): orientation from the IMU's total
      // delta; position pivots around the fixed RCM point along the
      // tool's current axis. rcm_position_ stays untouched.
      Eigen::Quaterniond q_init(pose_des_init_.linear());
      Eigen::Quaterniond q_des = (q_init * active_dq_).normalized();
      Eigen::Vector3d axis_now = q_des.toRotationMatrix().col(2);

      desired_pose_.translation() =
          rcm_position_ - (rcm_ref_depth_ + depth_delta) * axis_now;
      desired_pose_.linear() = q_des.toRotationMatrix();
    }

    // Diagnostic: print once right after capture, then roughly twice per
    // second, so we can see the exact numbers at the moment of any jump.
    if (debug_counter_ < 3 || debug_counter_ % 500 == 0) {
      RCLCPP_INFO(get_node()->get_logger(),
          "[TELEOP] D=%d depth_delta=%.4f cmd_dz=%.4f active_dq=(w%.3f,x%.3f,y%.3f,z%.3f) desired=(%.4f,%.4f,%.4f) rcm=(%.4f,%.4f,%.4f)",
          joystick_active_ ? 1 : 0, depth_delta, cmd_dz_,
          active_dq_.w(), active_dq_.x(), active_dq_.y(), active_dq_.z(),
          desired_pose_.translation().x(), desired_pose_.translation().y(), desired_pose_.translation().z(),
          rcm_position_.x(), rcm_position_.y(), rcm_position_.z());
    }
    debug_counter_++;
  }

  // ---- TRAJECTORY SHAPING (rate-limited reference fed to the law) ----
  double max_trans_step = dx_max_ * dt;
  double max_angle_step = dtheta_max_ * dt;
  delta_pose_d_ = rateLimitPose(delta_pose_d_, desired_pose_, max_trans_step, max_angle_step);

  // ---- CARTESIAN IMPEDANCE CONTROL LAW (acts on the TOOL TIP) -------
  // Flange kinematics computed ONCE per cycle here — reused below both to
  // derive the tip (for the control law) and for telemetry, instead of
  // walking the DH chain twice (once inside computeTipKinematics, once
  // again separately for /franka_tcp_pose) as before.
  KinematicsResult flange = computeKinematics(q_);
  KinematicsResult tip    = computeTipFromFlange(flange);
  const Eigen::Affine3d&            X_cur = tip.pose;
  const Eigen::Matrix<double,6,7>&  J     = tip.jacobian;

  Eigen::Matrix<double,6,1> error = poseError(delta_pose_d_, X_cur);
  Eigen::Matrix<double,6,1> Xdot = J * dq_;

  const double alpha = std::min(1.0, dt / (filter_tau_ + dt));
  Xdot_filtered_ = alpha * Xdot + (1.0 - alpha) * Xdot_filtered_;

  Eigen::Matrix<double,7,1> tau = J.transpose() * (K_ * error - D_ * Xdot_filtered_);

  // ---- NULL-SPACE PROJECTION (fixed-size types, damped task-space pinv) --
  Eigen::Matrix<double,6,6> JJt_damped =
      J * J.transpose() + lambda_ns_ * lambda_ns_ * Eigen::Matrix<double,6,6>::Identity();
  Eigen::Matrix<double,7,6> J_pinv = J.transpose() * JJt_damped.inverse();

  Eigen::Matrix<double,7,7> null_P =
      Eigen::Matrix<double,7,7>::Identity() - J.transpose() * J_pinv.transpose();
  Eigen::Matrix<double,7,1> tau_null =
      null_P * (k_ns_ * (q_nullspace_ - q_) - d_ns_ * dq_);

  tau += tau_null;

  // ---- TELEMETRY (FLANGE pose, reused from above — not recomputed) ----
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = get_node()->now();
  pose_msg.header.frame_id = robot_type_ + "_link0";


  pose_msg.pose.position.x = flange.pose.translation().x();
  pose_msg.pose.position.y = flange.pose.translation().y();
  pose_msg.pose.position.z = flange.pose.translation().z();

  Eigen::Quaterniond q_msg(flange.pose.linear());
  pose_msg.pose.orientation.x = q_msg.x();
  pose_msg.pose.orientation.y = q_msg.y();
  pose_msg.pose.orientation.z = q_msg.z();
  pose_msg.pose.orientation.w = q_msg.w();

  pub_tcp_pose_->publish(pose_msg);

  // Real TOOL TIP pose (reuses `tip`, already computed above for the
  // impedance law — includes the camera offset, unlike the flange pose).
  geometry_msgs::msg::PoseStamped tip_msg;
  tip_msg.header.stamp = pose_msg.header.stamp;
  tip_msg.header.frame_id = pose_msg.header.frame_id;
  tip_msg.pose.position.x = X_cur.translation().x();
  tip_msg.pose.position.y = X_cur.translation().y();
  tip_msg.pose.position.z = X_cur.translation().z();
  Eigen::Quaterniond q_tip(X_cur.linear());
  tip_msg.pose.orientation.x = q_tip.x();
  tip_msg.pose.orientation.y = q_tip.y();
  tip_msg.pose.orientation.z = q_tip.z();
  tip_msg.pose.orientation.w = q_tip.w();
  pub_tip_pose_->publish(tip_msg);

  if (phase_ == OperationPhase::TELEOP) {
    geometry_msgs::msg::PointStamped rcm_msg;
    rcm_msg.header.stamp = pose_msg.header.stamp;
    rcm_msg.header.frame_id = pose_msg.header.frame_id;
    rcm_msg.point.x = rcm_position_.x();
    rcm_msg.point.y = rcm_position_.y();
    rcm_msg.point.z = rcm_position_.z();
    pub_rcm_position_->publish(rcm_msg);
  }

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
void CartImp6DoF::updateJointStates() {
  for (int i = 0; i < num_joints; i++) {
    q_ (i) = state_interfaces_[2*i  ].get_value();
    dq_(i) = state_interfaces_[2*i+1].get_value();
  }
}

// ================================================================
// INTERFACE STATE CALLBACK (JOYSTICK / BUTTONS)
// ================================================================
void CartImp6DoF::interfaceStateCallback(
    const sensor_msgs::msg::JointState::SharedPtr msg) {

  if (!initialized_ || msg->name.empty()) return;
  std::lock_guard<std::mutex> lock(cmd_mutex_);

  if (msg->name[0] == "RESET") {
    // Always restore from pose_home_ (immutable snapshot from right after
    // verticalization) — undoes any Button C recalibration, so Reset is a
    // true full reset regardless of calibration state.
    desired_pose_  = pose_home_;
    delta_pose_d_  = pose_home_;   // immediate, not rate-limited — this is an emergency reset
    pose_des_init_ = pose_home_;
    rcm_ref_depth_ = rcm_ref_depth_initial_;
    rcm_position_  = pose_home_.translation()
                    + rcm_ref_depth_ * pose_home_.linear().col(2);
    cmd_dx_ = 0.0;
    cmd_dy_ = 0.0;
    // Re-baseline to 0, matching that the Python node also resets its
    // virtual_pos to 0 on this same button — not the old reference value,
    // which would otherwise get overwritten by the very next message and
    // leave depth_delta artificially non-zero.
    cmd_dz_ = 0.0;
    cmd_dz_at_rcm_capture_ = 0.0;
    active_dq_ = Eigen::Quaterniond::Identity();
    imu_initialized_ = false;
    phase_ = OperationPhase::TELEOP;
    RCLCPP_INFO(get_node()->get_logger(), "Emergency Reset Executed");
    return;
  }

  if (msg->name[0] == "SET_RCM_Z") {
    // Button C: the tool tip is physically touching the incision point
    // right now — recalibrate the RCM's Z to the tip's current Z. X,Y
    // keep working exactly as before (still driven by Button D tracking).
    // The reference depth resets to 0, since tip and RCM coincide at this
    // exact instant; ODrive reference also re-baselines to this instant.
    if (phase_ == OperationPhase::TELEOP) {
      KinematicsResult tip_now = computeTipKinematics(q_);
      rcm_position_.z() = tip_now.pose.translation().z();
      rcm_ref_depth_ = 0.0;
      cmd_dz_at_rcm_capture_ = cmd_dz_;
      // Keep the positioning-mode Z reference consistent with the new
      // calibration too (X,Y untouched), so Button D doesn't jump.
      pose_des_init_.translation().z() = rcm_position_.z();
      RCLCPP_INFO(get_node()->get_logger(), "RCM Z recalibrated at tip Z=%.4f", rcm_position_.z());
    }
    return;
  }

  // Joystick-active flag (Button D), carried in effort[1] of the state
  // message — read on every message, since TELEOP evaluates it every
  // control cycle (no one-shot edge to catch).
  if (msg->effort.size() > 1) {
    joystick_active_ = msg->effort[1] > 0.5;
  }

  if (msg->position.empty()) return;

  cmd_dz_ = msg->position[0];

  if (msg->position.size() > 2) {
    cmd_dx_ = msg->position[1];
    cmd_dy_ = msg->position[2];
  } else {
    cmd_dx_ = 0.0;
    cmd_dy_ = 0.0;
  }
}

// ================================================================
// INERTIAL SENSOR CALLBACK (IMU)
// ================================================================
void CartImp6DoF::imuCallback(
    const sensor_msgs::msg::Imu::SharedPtr msg) {

  if (!initialized_) return;
  std::lock_guard<std::mutex> lock(cmd_mutex_);

  Eigen::Quaterniond q_imu_raw(
      msg->orientation.w, msg->orientation.x,
      msg->orientation.y, msg->orientation.z
  );
  q_imu_raw.normalize();

  if (!imu_initialized_) {
      q_imu_init_ = q_imu_raw;
      imu_initialized_ = true;
      RCLCPP_INFO(get_node()->get_logger(), "IMU Zero Reference Frame Registered.");
      return;
  }

  Eigen::Quaterniond q_delta_imu = q_imu_init_.inverse() * q_imu_raw;
  q_delta_imu.normalize();

  Eigen::Quaterniond q_offset =
      Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ())) *
      Eigen::Quaterniond(Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitX()));

  active_dq_ = q_offset * q_delta_imu * q_offset.inverse();
  active_dq_.normalize();
  // TELEOP reads active_dq_ continuously every cycle when Button D is
  // released — no consume-flag needed here.
}

}  // namespace franka_controllers

PLUGINLIB_EXPORT_CLASS(
    franka_controllers::CartImp6DoF,
    controller_interface::ControllerInterface)