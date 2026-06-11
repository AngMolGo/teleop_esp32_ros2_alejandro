#include <vector>
#include <Eigen/Eigen>
#include <franka_ls2n/cart_imp_4dof.hpp>

namespace franka_controllers
{

  // ================================================================
  //  CINÉMATIQUE — paramètres DH Franka FR3
  // ================================================================

  static Eigen::Matrix4d DH(double alpha, double a, double d, double q) {
    Eigen::Matrix4d T;
    // Modified DH matrix:
    T << cos(q), -sin(q), 0.0, a,
         sin(q)*cos(alpha),  cos(q)*cos(alpha), -sin(alpha), -d*sin(alpha),
         sin(q)*sin(alpha),  cos(q)*sin(alpha),  cos(alpha),  d*cos(alpha),
         0,        0,                  0,                 1;
    return T;
  }

  // Paramètres DH du FR3 (7 joints + 1 segment fixe flasque)
  static const double DH_a[]     = {0, 0, 0, 0.0825, -0.0825, 0, 0.088, 0};
  static const double DH_d[]     = {0.333, 0, 0.316, 0, 0.384, 0, 0, 0.107};
  static const double DH_alpha[] = {0, -M_PI/2, M_PI/2, M_PI/2,
                                    -M_PI/2, M_PI/2, M_PI/2, 0};

  Eigen::Affine3d CartImp4DoF::getForwardKinematics(
      const Eigen::Matrix<double,7,1>& q) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 7; i++)
      T = T * DH(DH_alpha[i], DH_a[i], DH_d[i], q[i]);
    T = T * DH(DH_alpha[7], DH_a[7], DH_d[7], 0.0);
    return Eigen::Affine3d(T);
  }

  Eigen::Matrix<double,6,7> CartImp4DoF::getJacobian(
      const Eigen::Matrix<double,7,1>& q) {
    // Construire la chaîne T_0^i pour i = 0..7
    Eigen::Matrix4d chain[8];
    chain[0] = Eigen::Matrix4d::Identity();
    for (int i = 0; i < 7; i++)
      chain[i+1] = chain[i] * DH(DH_alpha[i], DH_a[i], DH_d[i], q[i]);
    Eigen::Vector3d p_ee = getForwardKinematics(q).translation();
    Eigen::Matrix<double,6,7> J;
    J.setZero();
    for (int i = 1; i < 8; i++) {
      Eigen::Vector3d z = chain[i].block<3,1>(0,2);
      Eigen::Vector3d p = chain[i].block<3,1>(0,3);
      J.block<3,1>(0,i-1) = z.cross(p_ee - p);   // partie linéaire
      J.block<3,1>(3,i-1) = z;                    // partie angulaire
    }
    return J;
  }

}