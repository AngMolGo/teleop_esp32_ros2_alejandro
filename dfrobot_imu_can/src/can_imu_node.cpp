#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <array>

// ── CANSimple config ─────────────────────────────────────────────────────────
static constexpr uint32_t NODE_ID     = 0x08;
static constexpr uint32_t CAN_ID_XY   = (NODE_ID << 5) | 0x00;  // 0x100
static constexpr uint32_t CAN_ID_ZW   = (NODE_ID << 5) | 0x01;  // 0x101

class ImuCanReceiverNode : public rclcpp::Node {
public:
  ImuCanReceiverNode() : Node("imu_can_receiver") {

    // — Publisher —
    pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", 10);

    // — CAN socket —
    sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_ < 0) {
      RCLCPP_FATAL(get_logger(), "Failed to open CAN socket: %s", strerror(errno));
      throw std::runtime_error("CAN socket open failed");
    }

    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, "can0", IFNAMSIZ - 1);
    ioctl(sock_, SIOCGIFINDEX, &ifr);

    struct sockaddr_can addr{};
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(sock_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
      RCLCPP_FATAL(get_logger(), "CAN bind failed: %s", strerror(errno));
      close(sock_);
      throw std::runtime_error("CAN bind failed");
    }

    // Filter: only accept our two CAN IDs
    struct can_filter filters[2];
    filters[0].can_id   = CAN_ID_XY;
    filters[0].can_mask = CAN_SFF_MASK;
    filters[1].can_id   = CAN_ID_ZW;
    filters[1].can_mask = CAN_SFF_MASK;
    setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters));

    
    timer_ = create_wall_timer(
      std::chrono::milliseconds(1),
      [this]() { readFrames(); }
    );

    RCLCPP_INFO(get_logger(),
      "IMU CAN receiver ready — can0, IDs 0x%03X / 0x%03X → /imu",
      CAN_ID_XY, CAN_ID_ZW);
  }

  ~ImuCanReceiverNode() { if (sock_ >= 0) close(sock_); }

private:
  void readFrames() {
    struct can_frame frame{};

    while (true) {
      ssize_t nbytes = recv(sock_, &frame, sizeof(frame), MSG_DONTWAIT);
      if (nbytes < 0) break;
      if (frame.can_dlc != 8) continue;

      uint32_t id = frame.can_id & CAN_SFF_MASK;

      if (id == CAN_ID_XY) {
        float qx, qy;
        std::memcpy(&qx, frame.data + 0, 4);
        std::memcpy(&qy, frame.data + 4, 4);
        quat_[0] = qx;
        quat_[1] = qy;
        received_[0] = true;
      }
      else if (id == CAN_ID_ZW) {
        float qz, qw;
        std::memcpy(&qz, frame.data + 0, 4);
        std::memcpy(&qw, frame.data + 4, 4);
        quat_[2] = qz;
        quat_[3] = qw;
        received_[1] = true;
      }

      if (received_[0] && received_[1]) {
        publish();
        received_.fill(false);
      }
    }
  }

  void publish() {
    auto msg = sensor_msgs::msg::Imu{};

    // Header
    msg.header.stamp    = now();
    msg.header.frame_id = "imu_link";

    // Quaternion — x, y, z, w
    msg.orientation.x = quat_[0];
    msg.orientation.y = quat_[1];
    msg.orientation.z = quat_[2];
    msg.orientation.w = quat_[3];

    // Covariance — BNO055 doesn't provide it;
    msg.orientation_covariance[0] = -1.0;
    // Angular velocity / linear acceleration not sent over CAN 
    msg.angular_velocity_covariance[0]    = -1.0;
    msg.linear_acceleration_covariance[0] = -1.0;

    pub_->publish(msg);

    RCLCPP_DEBUG(get_logger(),
      "IMU quat: x=%.4f y=%.4f z=%.4f w=%.4f",
      quat_[0], quat_[1], quat_[2], quat_[3]);
  }

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int sock_{-1};
  std::array<double, 4> quat_{};     
  std::array<bool, 2>   received_{}; 
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuCanReceiverNode>());
  rclcpp::shutdown();
  return 0;
}