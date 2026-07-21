#include <vector>
#include <Eigen/Eigen>
#include <franka_ls2n/cart_imp_6dof.hpp>

namespace franka_controllers
{

  // ================================================================
  //  CINÉMATIQUE — paramètres DH Franka FR3
  // ================================================================

static Eigen::Matrix4d DH(double alpha, double a, double d, double q) {
  Eigen::Matrix4d T;
  T << cos(q), -sin(q), 0.0, a,
       sin(q)*cos(alpha),  cos(q)*cos(alpha), -sin(alpha), -d*sin(alpha),
       sin(q)*sin(alpha),  cos(q)*sin(alpha),  cos(alpha),  d*cos(alpha),
       0,        0,                  0,                 1;
  return T;
}

static const double DH_a[]     = {0, 0, 0, 0.0825, -0.0825, 0, 0.088, 0};
static const double DH_d[]     = {0.333, 0, 0.316, 0, 0.384, 0, 0, 0.107};
static const double DH_alpha[] = {0, -M_PI/2, M_PI/2, M_PI/2,
                                   -M_PI/2, M_PI/2, M_PI/2, 0};

Eigen::Matrix3d CartImp6DoF::skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S <<     0, -v.z(),  v.y(),
        v.z(),      0, -v.x(),
       -v.y(),  v.x(),      0;
  return S;
}

// Forward kinematics + Jacobian at the FLANGE, in a single DH-chain pass.
KinematicsResult CartImp6DoF::computeKinematics(
    const Eigen::Matrix<double,7,1>& q) {

  Eigen::Matrix4d chain[8];
  chain[0] = Eigen::Matrix4d::Identity();
  for (int i = 0; i < 7; i++)
    chain[i+1] = chain[i] * DH(DH_alpha[i], DH_a[i], DH_d[i], q[i]);

  Eigen::Matrix4d T_ee = chain[7] * DH(DH_alpha[7], DH_a[7], DH_d[7], 0.0);

  KinematicsResult result;
  result.pose = Eigen::Affine3d(T_ee);

  Eigen::Vector3d p_ee = result.pose.translation();

  result.jacobian.setZero();
  for (int i = 1; i < 8; i++) {
    Eigen::Vector3d z = chain[i].block<3,1>(0,2);
    Eigen::Vector3d p = chain[i].block<3,1>(0,3);
    result.jacobian.block<3,1>(0,i-1) = z.cross(p_ee - p);
    result.jacobian.block<3,1>(3,i-1) = z;
  }

  return result;
}

// Forward kinematics + Jacobian at the CAMERA TIP, derived from an
// ALREADY-COMPUTED flange result (avoids re-walking the DH chain when the
// caller already has `flange` from computeKinematics(), e.g. once per
// control cycle instead of twice).
//
// Position:  p_tip = p_flange + R_flange * T_tool_.translation()
// Rotation:  R_tip = R_flange * T_tool_.linear()
// Jacobian:  rigid-body offset by r = p_tip - p_flange
//            v_tip     = v_flange + omega x r  =>  J_tip_lin = J_lin - skew(r)*J_ang
//            omega_tip = omega_flange           =>  J_tip_ang = J_ang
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

// Convenience wrapper for one-shot call sites (verticalization capture,
// Button C recalibration) that don't already have a flange result handy.
// The per-cycle control loop should call computeKinematics() once and use
// computeTipFromFlange() directly instead, to avoid walking the DH chain
// twice per cycle.
KinematicsResult CartImp6DoF::computeTipKinematics(
    const Eigen::Matrix<double,7,1>& q) {
  return computeTipFromFlange(computeKinematics(q));
}

}  // namespace franka_controllers