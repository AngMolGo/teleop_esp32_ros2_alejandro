#include <vector>
#include <Eigen/Eigen>
#include <franka_ls2n/cart_imp_6dof.hpp>

namespace franka_controllers
{

  // ================================================================
  //  KINEMATICS — Franka FR3 DH parameters
  // ================================================================

// Builds one Denavit-Hartenberg transform (modified convention) for a
// single joint, given its DH parameters and current joint angle.
static Eigen::Matrix4d DH(double alpha, double a, double d, double q) {
  Eigen::Matrix4d T;
  T << cos(q), -sin(q), 0.0, a,
       sin(q)*cos(alpha),  cos(q)*cos(alpha), -sin(alpha), -d*sin(alpha),
       sin(q)*sin(alpha),  cos(q)*sin(alpha),  cos(alpha),  d*cos(alpha),
       0,        0,                  0,                 1;
  return T;
}

// FR3 DH parameters (7 joints + 1 fixed flange segment)
static const double DH_a[]     = {0, 0, 0, 0.0825, -0.0825, 0, 0.088, 0};
static const double DH_d[]     = {0.333, 0, 0.316, 0, 0.384, 0, 0, 0.107};
static const double DH_alpha[] = {0, -M_PI/2, M_PI/2, M_PI/2,
                                   -M_PI/2, M_PI/2, M_PI/2, 0};

// Builds the 3x3 skew-symmetric matrix of a vector, used below to turn a
// cross product (v x x) into a matrix multiplication (skew(v) * x).
Eigen::Matrix3d CartImp6DoF::skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S <<     0, -v.z(),  v.y(),
        v.z(),      0, -v.x(),
       -v.y(),  v.x(),      0;
  return S;
}

// Computes the flange's pose and Jacobian together, walking the DH chain
// only once (instead of once for the pose and again for the Jacobian).
KinematicsResult CartImp6DoF::computeKinematics(
    const Eigen::Matrix<double,7,1>& q) {

  // T_0^i for i = 0..7 (one transform per joint)
  Eigen::Matrix4d chain[8];
  chain[0] = Eigen::Matrix4d::Identity();
  for (int i = 0; i < 7; i++)
    chain[i+1] = chain[i] * DH(DH_alpha[i], DH_a[i], DH_d[i], q[i]);

  // Fixed flange segment (joint 8, no motion)
  Eigen::Matrix4d T_ee = chain[7] * DH(DH_alpha[7], DH_a[7], DH_d[7], 0.0);

  KinematicsResult result;
  result.pose = Eigen::Affine3d(T_ee);

  Eigen::Vector3d p_ee = result.pose.translation();

  // Standard geometric Jacobian for a serial revolute-joint arm: each
  // column comes from that joint's rotation axis (z) and position (p).
  result.jacobian.setZero();
  for (int i = 1; i < 8; i++) {
    Eigen::Vector3d z = chain[i].block<3,1>(0,2);
    Eigen::Vector3d p = chain[i].block<3,1>(0,3);
    result.jacobian.block<3,1>(0,i-1) = z.cross(p_ee - p);   // linear part
    result.jacobian.block<3,1>(3,i-1) = z;                    // angular part
  }

  return result;
}

// Computes the camera tip's pose and Jacobian from an ALREADY-COMPUTED
// flange result. This avoids re-walking the DH chain when the caller
// already has `flange` from computeKinematics() — used once per control
// cycle instead of twice.
//
// Position:  p_tip = p_flange + R_flange * T_tool_.translation()
// Rotation:  R_tip = R_flange * T_tool_.linear()
// Jacobian:  the tip moves rigidly with the flange, offset by
//            r = p_tip - p_flange, so:
//              v_tip     = v_flange + omega x r
//                        =>  J_tip_linear  = J_linear - skew(r) * J_angular
//              omega_tip = omega_flange
//                        =>  J_tip_angular = J_angular
KinematicsResult CartImp6DoF::computeTipFromFlange(
    const KinematicsResult& flange) {

  KinematicsResult tip;
  tip.pose = flange.pose * T_tool_;

  Eigen::Vector3d r = tip.pose.translation() - flange.pose.translation();

  tip.jacobian.setZero();
  tip.jacobian.block<3,7>(0,0) =
      flange.jacobian.block<3,7>(0,0) - skew(r) * flange.jacobian.block<3,7>(3,0);
  tip.jacobian.block<3,7>(3,0) = flange.jacobian.block<3,7>(3,0);

  return tip;
}

// Convenience version for one-shot uses (verticalization capture, Button C
// recalibration) that don't already have a flange result on hand.
// The main control loop should call computeKinematics() once per cycle
// and pass it straight into computeTipFromFlange(), instead of calling
// this — that way the DH chain is only walked once per cycle, not twice.
KinematicsResult CartImp6DoF::computeTipKinematics(
    const Eigen::Matrix<double,7,1>& q) {
  return computeTipFromFlange(computeKinematics(q));
}

}  // namespace franka_controllers