#pragma once

// ================================================================
//  cart_imp_6dof.hpp
//
//  Control law:
//    tau = J_tip^T * [ K*(X_des - X_tip) - D*(J_tip*dq) ]
//
//  The controlled frame is the TIP of the laparoscopic camera tool
//  (a fixed offset from the flange), not the flange itself.
//
//  Operation phases:
//    VERTICALIZING - Runs automatically right after INIT. Rotates the tool
//                     in place (position stays fixed) until its Z axis
//                     points straight down. Once done, the RCM depth (Z)
//                     and a reference ODrive reading are captured, based
//                     on the tip's position at that moment.
//    TELEOP        - The normal operating phase, active from then on.
//                     Checked every cycle, no one-time switch:
//                       - Button D held: positioning mode. The joystick
//                         moves X,Y (and the ODrive moves Z) directly.
//                         The camera stays vertical (IMU input is
//                         ignored). The RCM's X,Y keeps following the
//                         tip's current X,Y.
//                       - Button D released: RCM mode. Orientation comes
//                         from the IMU. Position pivots around the fixed
//                         RCM point, along the tool's current axis. The
//                         RCM point itself does not move.
//
//  Manual command from the terminal:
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
#include "geometry_msgs/msg/pose_stamped.hpp" // used by the RViz visualization script
#include "geometry_msgs/msg/point_stamped.hpp" // publishes the RCM point, for RViz

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_controllers {

// Holds a pose and its Jacobian together, since they're always computed
// in the same DH-chain pass.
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

  // ROS callbacks
  void interfaceStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  // ROS infrastructure
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_cmd_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr        sub_imu_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tcp_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_tip_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_rcm_position_;

  std::string robot_type_;
  const int   num_joints = 7;

  // Joint states, read from the hardware each cycle
  Eigen::Matrix<double,7,1> q_;
  Eigen::Matrix<double,7,1> dq_;
  Eigen::Matrix<double,7,1> q_nullspace_;   // resting joint config, used by the null-space term

  // Cartesian targets, all expressed at the TOOL TIP frame
  Eigen::Affine3d desired_pose_;    // instant target — always exactly on the RCM constraint
  Eigen::Affine3d delta_pose_d_;    // smoothed reference actually sent to the impedance law
  Eigen::Affine3d pose_des_init_;   // baseline for the Z math — can shift via Button C
  Eigen::Affine3d pose_home_;       // fixed pose right after verticalization — what Reset returns to

  // Speed limits for delta_pose_d_. These cap how fast the reference is
  // allowed to move each cycle, so a sudden IMU/joystick jump doesn't
  // outrun what the impedance gains can actually follow (this is what
  // keeps the tip on the RCM path mid-motion, not just at the start/end).
  // Translation is left almost unlimited on purpose: the jump problem
  // came from ORIENTATION changes (the IMU pivoting through the lever
  // arm), not translation. Keeping translation fast also keeps the
  // haptic wall responsive, since it reacts to the tip's real position.
  const double dx_max_     = 2.0;                  // m/s
  const double dtheta_max_ = 45.0 * M_PI / 180.0;   // rad/s

  // ---- Tool offset (flange -> laparoscopic camera tip) -----------
  // Placeholder values for bench testing — replace with the real
  // measured length/angle once the actual instrument is available.
  const double tool_length_ = 0.15;    // meters
  const double tool_angle_  = M_PI / 6.0;   // 30 degree tilt about the flange's local Y axis
  Eigen::Affine3d T_tool_;             // fixed transform from the flange to the tip

  // ---- RCM (Remote Center of Motion) state --------------------------
  // Placeholder: how far (in meters) the RCM point sits below the tip
  // right after verticalization. Replace with the real measured value
  // once the pelvic trainer fixture is ready. rcm_ref_depth_ gets reset
  // to 0 by Button C's recalibration; rcm_ref_depth_initial_ never
  // changes, and is what Reset restores.
  const double rcm_ref_depth_initial_ = 0.15;
  double rcm_ref_depth_ = rcm_ref_depth_initial_;

  OperationPhase   phase_ = OperationPhase::VERTICALIZING;
  Eigen::Vector3d  rcm_position_;
  double           cmd_dz_at_rcm_capture_ = 0.0;   // ODrive reading at the current Z reference
  Eigen::Quaterniond q_vert_start_;
  Eigen::Quaterniond q_vert_target_;
  double           vert_t_ = 0.0;
  const double     vert_duration_ = 3.0;   // seconds the verticalization rotation takes
  int              debug_counter_ = 0;     // slows down the debug prints in TELEOP

  // Whether Button D (joystick) is currently held, sent over in the
  // /interface_state message. Checked every cycle to pick positioning
  // mode vs. RCM mode — there's no one-time switch or lock.
  bool joystick_active_ = false;

  // Impedance gains
  Eigen::Matrix<double,6,6> K_;   // stiffness
  Eigen::Matrix<double,6,6> D_;   // damping

  // Null-space gains — keep the arm near a comfortable joint configuration
  // without affecting the tip's Cartesian motion
  const double k_ns_ = 15.0;
  const double d_ns_ = 2.0 * std::sqrt(k_ns_);
  const double lambda_ns_ = 0.02;

  // Startup sequence
  bool initialized_  = false;
  int  init_counter_ = 0;
  const int wait_cycles_ = 1000;   // how long to wait (in cycles) before capturing the start pose

  // Protects the shared state below from being read/written at the same
  // time by the control loop and the ROS callbacks
  std::mutex cmd_mutex_;

  // Teleoperation input: joystick/ODrive translation
  double cmd_dx_ {0.0};
  double cmd_dy_ {0.0};
  double cmd_dz_ {0.0};

  // Teleoperation input: IMU orientation
  bool               imu_initialized_ = false;
  Eigen::Quaterniond q_imu_init_;         // IMU reading captured as the "zero" reference
  Eigen::Quaterniond active_dq_ {Eigen::Quaterniond::Identity()};   // total rotation since then

  // Velocity filtering, for the damping term
  Eigen::Matrix<double,6,1> Xdot_filtered_;
  double filter_tau_ = 0.05;   // filter time constant, in seconds
};

}  // namespace franka_controllers