#pragma once

// ================================================================
//  cart_imp_6dof.hpp
//
//  Loi de commande :
//    tau = J_tip^T * [ K*(X_des - X_tip) - D*(J_tip*dq) ]
//
//  The controlled frame is the TIP of the laparoscopic camera tool
//  (fixed offset from the flange), not the flange itself.
//
//  Operation phases:
//    VERTICALIZING - automatic, starts right after INIT. Slerps the tool
//                     orientation in place (position fixed) until the tool
//                     Z axis is aligned with world -Z. On completion, the
//                     RCM depth (Z) and reference cmd_dz_ are captured,
//                     below the tip's current position.
//    TELEOP        - permanent afterward. Evaluated every cycle, no
//                     one-shot transition or lock:
//                       - Button D held: positioning mode. Joystick moves
//                         X,Y (and ODrive Z) directly, camera stays
//                         vertical (IMU ignored), RCM's X,Y is
//                         continuously re-synced to the tip's X,Y.
//                       - Button D released: RCM mode. Orientation comes
//                         from the IMU's total delta; position pivots
//                         around the fixed RCM point along the tool's
//                         current axis. RCM stays untouched.
//
//  Commande depuis le terminal :
//    ros2 topic pub --times 1 /interface_state sensor_msgs/msg/JointState
//      "{position: [dz, drx, dry, drz]}"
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
#include "geometry_msgs/msg/point_stamped.hpp" // RCM point, for RViz visualization

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_controllers {

// Pose and Jacobian computed together in a single DH-chain pass.
struct KinematicsResult {
  Eigen::Affine3d           pose;
  Eigen::Matrix<double,6,7> jacobian;
};

enum class OperationPhase {
  VERTICALIZING,
  TELEOP
};

class CartImp6DoF : public controller_interface::ControllerInterface {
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
  KinematicsResult          computeKinematics(const Eigen::Matrix<double,7,1>& q);
  KinematicsResult          computeTipFromFlange(const KinematicsResult& flange);
  KinematicsResult          computeTipKinematics(const Eigen::Matrix<double,7,1>& q);
  Eigen::Matrix<double,6,1> poseError(const Eigen::Affine3d& desired,
                                       const Eigen::Affine3d& current);
  Eigen::Affine3d           rateLimitPose(const Eigen::Affine3d& current,
                                           const Eigen::Affine3d& target,
                                           double max_trans_step, double max_angle_step);
  static Eigen::Matrix3d    skew(const Eigen::Vector3d& v);

  // ROS Callbacks
  void interfaceStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  // ROS Infrastructure
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_cmd_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr        sub_imu_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tcp_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tip_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_rcm_position_;

  std::string robot_type_;
  const int   num_joints = 7;

  // Joint states
  Eigen::Matrix<double,7,1> q_;
  Eigen::Matrix<double,7,1> dq_;
  Eigen::Matrix<double,7,1> q_nullspace_;

  // Cartesian targets (expressed at the TOOL TIP frame)
  Eigen::Affine3d desired_pose_;    // Instantaneous target — always exactly on the RCM constraint
  Eigen::Affine3d delta_pose_d_;    // Rate-limited reference actually fed to the impedance law
  Eigen::Affine3d pose_des_init_;   // Working reference for depth_delta math — CAN shift (Z) via Button C
  Eigen::Affine3d pose_home_;       // Immutable pose right after verticalization — what Reset restores

  // Rate limits for delta_pose_d_ — caps how fast the fed reference can move
  // per cycle, so abrupt IMU/joystick jumps don't outrun what the impedance
  // gains can actually track (avoids mid-trajectory deviation from the RCM
  // constraint even though start/end points match).
  // Translation is loosened well above the impedance controller's real
  // tracking bandwidth (i.e. effectively unlimited) — the RCM jump problem
  // was caused by ORIENTATION swings (IMU pivoting via the lever arm), not
  // translation. Keeping translation snappy avoids delaying the haptic
  // wall, which reacts to the tip's real (tracked) position.
  const double dx_max_     = 2.0;                    // m/s
  const double dtheta_max_ = 45.0 * M_PI / 180.0;    // rad/s

  // ---- Tool offset (flange -> laparoscopic camera tip) -----------
  // Placeholder values for bench testing — replace with the measured
  // length/angle of the real instrument once available.
  const double tool_length_ = 0.15;              // m
  const double tool_angle_  = M_PI / 6.0;         // 30 deg pitch about local Y
  Eigen::Affine3d T_tool_;                        // fixed flange -> tip transform

  // ---- RCM state ---------------------------------------------------
  // Placeholder: fixed depth (m) from the tip position right after
  // verticalization down to the RCM point. Replace with the real measured
  // value once the pelvic trainer fixture is available. rcm_ref_depth_
  // is re-calibrated to 0 by Button C; rcm_ref_depth_initial_ never
  // changes, and is what Reset restores.
  const double rcm_ref_depth_initial_ = 0.15;
  double rcm_ref_depth_ = rcm_ref_depth_initial_;

  OperationPhase   phase_ = OperationPhase::VERTICALIZING;
  Eigen::Vector3d  rcm_position_;
  double           cmd_dz_at_rcm_capture_ = 0.0;  // ODrive reading at the current depth reference
  Eigen::Quaterniond q_vert_start_;
  Eigen::Quaterniond q_vert_target_;
  double           vert_t_ = 0.0;
  const double     vert_duration_ = 3.0;   // seconds for the slerp
  int              debug_counter_ = 0;     // throttles diagnostic logging in TELEOP

  // Joystick XY activity flag (Button D held/released), carried in the
  // /interface_state message. Gates positioning-vs-RCM behavior every
  // cycle — no one-shot transition or lock.
  bool joystick_active_ = false;

  // Impedance gains
  Eigen::Matrix<double,6,6> K_;
  Eigen::Matrix<double,6,6> D_;

  // Null-space gains
  const double k_ns_ = 15.0;
  const double d_ns_ = 2.0 * std::sqrt(k_ns_);
  const double lambda_ns_ = 0.02;

  // Initialization and lifecycle
  bool initialized_  = false;
  int  init_counter_ = 0;
  const int wait_cycles_ = 1000;

  // Thread safety
  std::mutex cmd_mutex_;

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
  double filter_tau_ = 0.05;
};

}  // namespace franka_controllers