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

namespace franka_controllers {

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

// ================================================================
//  ERREUR CARTÉSIENNE 6D
//    erreur_pos = X_des - X_cur  (repère base)
//    erreur_ori = partie vectorielle de q_err 
//                 avec q_err = q_cur^{-1} * q_des
// ================================================================

Eigen::Matrix<double,6,1> CartImp4DoF::poseError(
    const Eigen::Affine3d& desired,
    const Eigen::Affine3d& current) {

  Eigen::Matrix<double,6,1> err;

  err.head(3) = desired.translation() - current.translation();

  Eigen::Matrix3d R_des = desired.linear();
  Eigen::Matrix3d R_cur = current.linear();
  
  Eigen::Matrix3d R_err = R_des * R_cur.transpose();

  Eigen::AngleAxisd angle_axis(R_err);

  double angle = angle_axis.angle();
  Eigen::Vector3d rot_axis = angle_axis.axis();
  Eigen::Vector3d rot_error = rot_axis * angle;

  err.tail(3) = rot_error;

  return err;
}

// ================================================================
//  LIFECYCLE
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

CallbackReturn CartImp4DoF::on_configure(
    const rclcpp_lifecycle::State&) {

  robot_type_ = get_node()->get_parameter("robot_type").as_string();

  auto k = get_node()->get_parameter("cartesian_stiffness").as_double_array();
  auto d = get_node()->get_parameter("cartesian_damping").as_double_array();
  K_.setZero(); D_.setZero();
  for (int i = 0; i < 6; i++) { K_(i,i) = k[i]; D_(i,i) = d[i]; }

  sub_cmd_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
      "/interface_state", 10,
      std::bind(&CartImp4DoF::interfaceStateCallback,
                this, std::placeholders::_1));
  sub_imu_ = get_node()->create_subscription<sensor_msgs::msg::Imu>(
      "/imu", 10,
      std::bind(&CartImp4DoF::imuCallback,
                this, std::placeholders::_1));

  RCLCPP_INFO(get_node()->get_logger(), "Configuré — robot: %s", robot_type_.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartImp4DoF::on_activate(
    const rclcpp_lifecycle::State&) {
  initialized_  = false;

  active_dz_ = 0.0;
  
  active_drx_ = 0.0;
  active_dry_ = 0.0;
  active_drz_ = 0.0;
  active_dq_ = Eigen::Quaterniond::Identity();
 
  init_counter_ = 0;
  has_cmd_      = false;
  q_.setZero(); dq_.setZero();
 
  RCLCPP_INFO(get_node()->get_logger(), "Activé — stabilisation (%d cycles)...", wait_cycles_);
  return CallbackReturn::SUCCESS;
}

// ================================================================
//  UPDATE — 1000 Hz
// ================================================================
controller_interface::return_type CartImp4DoF::update(
    const rclcpp::Time&, const rclcpp::Duration&) {

  // 1. Lire les états articulaires
  updateJointStates();

  // ---- PHASE D'INITIALISATION -----------------------------------
  // Couples nuls pendant wait_cycles_ cycles.
  // Quand les encodeurs sont stables, on capture la pose initiale
  // comme cible : le robot reste immobile.
  if (!initialized_) {
    for (int i = 0; i < num_joints; i++)
      command_interfaces_[i].set_value(0.0);

    if (++init_counter_ > wait_cycles_ && q_.norm() > 0.01) {
      desired_pose_  = getForwardKinematics(q_);
      pose_des_init_ = desired_pose_;          // ← ligne ajoutée
      q_nullspace_   = q_;
      initialized_   = true;
      
      Eigen::Matrix3d R = desired_pose_.linear();
      RCLCPP_INFO(get_node()->get_logger(),
          "col(0) X outil: (%.3f, %.3f, %.3f)", R(0,0), R(1,0), R(2,0));
      RCLCPP_INFO(get_node()->get_logger(),
          "col(1) Y outil: (%.3f, %.3f, %.3f)", R(0,1), R(1,1), R(2,1));
      RCLCPP_INFO(get_node()->get_logger(),
          "col(2) Z outil: (%.3f, %.3f, %.3f)", R(0,2), R(1,2), R(2,2));

      RCLCPP_INFO(get_node()->get_logger(),
        "INITIALISÉ — pos=(%.3f, %.3f, %.3f)",
        desired_pose_.translation().x(),
        desired_pose_.translation().y(),
        desired_pose_.translation().z());

      Eigen::Matrix<double,6,7>  J     = getJacobian(q_);
      RCLCPP_INFO(get_node()->get_logger(),
          "q_actuel: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6));
      RCLCPP_INFO(get_node()->get_logger(),
          "J1i: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", J(0,0), J(0,1), J(0,2), J(0,3), J(0,4), J(0,5), J(0,6));
      RCLCPP_INFO(get_node()->get_logger(),
          "J2i: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", J(1,0), J(1,1), J(1,2), J(1,3), J(1,4), J(1,5), J(1,6));
      RCLCPP_INFO(get_node()->get_logger(),
          "J3i: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", J(2,0), J(2,1), J(2,2), J(2,3), J(2,4), J(2,5), J(2,6));
      RCLCPP_INFO(get_node()->get_logger(),
          "J4i: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", J(3,0), J(3,1), J(3,2), J(3,3), J(3,4), J(3,5), J(3,6));
      RCLCPP_INFO(get_node()->get_logger(),
          "J5i: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", J(4,0), J(4,1), J(4,2), J(4,3), J(4,4), J(4,5), J(4,6));
      RCLCPP_INFO(get_node()->get_logger(),
          "J6i: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", J(5,0), J(5,1), J(5,2), J(5,3), J(5,4), J(5,5), J(5,6));
    }
    return controller_interface::return_type::OK;
  }

  // ---- LECTURE DE LA COMMANDE -----------------------------------

  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);


  if (has_cmd_) {
      // 1. TRANSLATION : Offset absolu depuis la pose initiale
      Eigen::Vector3d z_outil_init = pose_des_init_.linear().col(2);
      desired_pose_.translation() = pose_des_init_.translation() 
                                    - cmd_dz_ * z_outil_init;

      // 2. ROTATION : Application directe du quaternion IMU sur la rotation initiale
      Eigen::Quaterniond q_init(pose_des_init_.linear());
      // On calcule le nouveau quaternion désiré
      Eigen::Quaterniond q_des = q_init * active_dq_;
      desired_pose_.linear() = (q_init * active_dq_).normalized().toRotationMatrix();

      has_cmd_ = false;
  }



  }

  // ---- LOI D'IMPÉDANCE -----------------------------------------
  // tau = J^T * [ K*(X_des - X_cur) - D*(J*dq) ]
  Eigen::Affine3d            X_cur = getForwardKinematics(q_);
  Eigen::Matrix<double,6,7>  J     = getJacobian(q_);

  // Erreur cartésienne 6D
  Eigen::Matrix<double,6,1> error = poseError(desired_pose_, X_cur);

  // Vitesse cartésienne courante : Xdot = J * dq
  Eigen::Matrix<double,6,1> Xdot = J * dq_;

  // Couple d'impédance
  Eigen::VectorXd tau = J.transpose() * (K_ * error - D_ * Xdot);

  // ---- NULL-SPACE : maintenir la configuration initiale ---------
  // Projete un rappel articulaire dans le null-space de J
  // pour éviter la dérive des coudes sans perturber la tâche.
  Eigen::MatrixXd JJT      = J * J.transpose();
  Eigen::MatrixXd J_pinv   = J.transpose() * JJT.inverse();
  Eigen::MatrixXd null_P   = Eigen::MatrixXd::Identity(7,7) - J_pinv * J;
  Eigen::VectorXd tau_null = null_P * (k_ns_ * (q_nullspace_ - q_) - d_ns_ * dq_);

  tau += tau_null;

  // ---- ENVOI COUPLES (saturation sécurité ±50 Nm) --------------
  for (int i = 0; i < num_joints; i++)
  {
    double tau_cmd = std::max(-50.0, std::min(50.0, tau(i)));
    command_interfaces_[i].set_value(tau_cmd);
  }

  return controller_interface::return_type::OK;
}

// ================================================================
//  updateJointStates
// ================================================================
void CartImp4DoF::updateJointStates() {
  for (int i = 0; i < num_joints; i++) {
    q_ (i) = state_interfaces_[2*i  ].get_value();
    dq_(i) = state_interfaces_[2*i+1].get_value();
  }
}

// ================================================================
//  interfaceStateCallback
// ================================================================
void CartImp4DoF::interfaceStateCallback(
    const sensor_msgs::msg::JointState::SharedPtr msg) {

  if (!initialized_ || msg->position.empty()) return;
  std::lock_guard<std::mutex> lock(cmd_mutex_);
  

  if (has_cmd_) {
    RCLCPP_DEBUG(get_node()->get_logger(), "Commande ignorée (précédente pas encore appliquée)");
    return;
  }

  cmd_dz_  =  msg->position[0];
  cmd_drx_ = 0;
  cmd_dry_ = 0;
  cmd_drz_ = 0;
  has_cmd_ = true;
}


void CartImp4DoF::imuCallback(
    const sensor_msgs::msg::Imu::SharedPtr msg) {

  if (!initialized_) return;
  std::lock_guard<std::mutex> lock(cmd_mutex_);

  // 1. On récupère le quaternion brut de l'IMU (sans bricoler les axes ici)
  Eigen::Quaterniond q_imu_raw(
      msg->orientation.w, msg->orientation.x, 
      msg->orientation.y, msg->orientation.z
  );
  q_imu_raw.normalize();

  // 2. "Photo" initiale
  if (!imu_initialized_) {
      q_imu_init_ = q_imu_raw;
      imu_initialized_ = true;
      RCLCPP_INFO(get_node()->get_logger(), "IMU de référence enregistrée !");
      return; 
  }

  // 3. Calcul du Delta (Rotation relative dans le repère propre de l'IMU)
  Eigen::Quaterniond q_delta_imu = q_imu_init_.inverse() * q_imu_raw;
  q_delta_imu.normalize();

  // 4. Création du quaternion d'Offset (Matrice de passage IMU -> Franka)
  // - On corrige le décalage de 45° (Pi/4) natif du Franka autour de Z.
  // - On applique le basculement de -90° (-Pi/2) autour de X dont on a parlé hier
  //   pour aligner l'axe Z de l'outil sur la profondeur.
  Eigen::Quaterniond q_offset = 
      Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ())) *
      Eigen::Quaterniond(Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitX()));

  // 5. Transformation du delta IMU vers le delta Robot
  // Formule mathématique : q_robot = offset * q_imu * offset^-1
  active_dq_ = q_offset * q_delta_imu * q_offset.inverse();
  active_dq_.normalize();

  // On lève le drapeau pour le update()
  has_cmd_ = true; 
}


}  // namespace franka_controllers

PLUGINLIB_EXPORT_CLASS(
    franka_controllers::CartImp4DoF,
    controller_interface::ControllerInterface)