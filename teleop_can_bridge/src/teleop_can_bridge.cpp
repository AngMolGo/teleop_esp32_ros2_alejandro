#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float64.hpp>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <array>

// This node listens on can0 for messages sent by the ESP32 (IMU
// orientation, joystick, and trigger), and republishes them as normal
// ROS2 topics for the rest of the stack to use.

static constexpr uint32_t NODE_ID          = 0x08;
static constexpr uint32_t CAN_ID_XY        = (NODE_ID << 5) | 0x00;  // 0x100
static constexpr uint32_t CAN_ID_ZW        = (NODE_ID << 5) | 0x01;  // 0x101
static constexpr uint32_t CAN_ID_JOYSTICK  = 0x102;                  // joystick + trigger

class RobotCanReceiverNode : public rclcpp::Node {
public:
  RobotCanReceiverNode() : Node("teleop_can_bridge") {

    imu_pub_     = create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    joy_pub_     = create_publisher<sensor_msgs::msg::Joy>("joy", 10);
    // AS5048B trigger, already scaled to 0-100% by the ESP32
    trigger_pub_ = create_publisher<std_msgs::msg::Float64>("/trigger", 10);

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

    // Only listen for the 3 message IDs we actually care about
    struct can_filter filters[3];
    filters[0].can_id   = CAN_ID_XY;
    filters[0].can_mask = CAN_SFF_MASK;
    filters[1].can_id   = CAN_ID_ZW;
    filters[1].can_mask = CAN_SFF_MASK;
    filters[2].can_id   = CAN_ID_JOYSTICK;
    filters[2].can_mask = CAN_SFF_MASK;
    setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters));

    // Poll for new CAN frames every millisecond
    timer_ = create_wall_timer(
      std::chrono::milliseconds(1),
      [this]() { readFrames(); }
    );

    RCLCPP_INFO(get_logger(), "CAN receiver ready on can0 (IMU + Joystick + Trigger)");
  }

  ~RobotCanReceiverNode() { if (sock_ >= 0) close(sock_); }

private:
  // Reads every CAN frame currently waiting, and handles each one based
  // on its ID. Runs until there's nothing left to read this cycle.
  void readFrames() {
    struct can_frame frame{};

    while (true) {
      ssize_t nbytes = recv(sock_, &frame, sizeof(frame), MSG_DONTWAIT);
      if (nbytes < 0) break;  // nothing more to read right now

      uint32_t id = frame.can_id & CAN_SFF_MASK;

      if (id == CAN_ID_XY && frame.can_dlc == 8) {
        float qx, qy;
        std::memcpy(&qx, frame.data + 0, 4);
        std::memcpy(&qy, frame.data + 4, 4);
        quat_[0] = qx; quat_[1] = qy;
        received_[0] = true;
      }
      else if (id == CAN_ID_ZW && frame.can_dlc == 8) {
        float qz, qw;
        std::memcpy(&qz, frame.data + 0, 4);
        std::memcpy(&qw, frame.data + 4, 4);
        quat_[2] = qz; quat_[3] = qw;
        received_[1] = true;
      }
      else if (id == CAN_ID_JOYSTICK && frame.can_dlc >= 7) {
        processAndPublishJoy(frame);
      }

      // The IMU quaternion arrives as two separate frames (X,Y then
      // Z,W) — only publish once we have both halves.
      if (received_[0] && received_[1]) {
        publishImu();
        received_.fill(false);
      }
    }
  }

  void publishImu() {
    auto msg = sensor_msgs::msg::Imu{};
    msg.header.stamp    = now();
    msg.header.frame_id = "imu_link";

    msg.orientation.x = quat_[0];
    msg.orientation.y = quat_[1];
    msg.orientation.z = quat_[2];
    msg.orientation.w = quat_[3];

    // -1 marks these as "not available" — this IMU only reports orientation
    msg.orientation_covariance[0] = -1.0;
    msg.angular_velocity_covariance[0]    = -1.0;
    msg.linear_acceleration_covariance[0] = -1.0;

    imu_pub_->publish(msg);
  }

  void processAndPublishJoy(const struct can_frame& frame) {
    auto msg = sensor_msgs::msg::Joy{};
    msg.header.stamp = now();
    msg.header.frame_id = "joy_link";

    msg.axes.push_back(static_cast<float>(frame.data[0])); // X axis
    msg.axes.push_back(static_cast<float>(frame.data[1])); // Y axis

    for (int i = 2; i < 7; ++i) {
      msg.buttons.push_back(frame.data[i]);
    }

    joy_pub_->publish(msg);

    // Byte 7 carries the AS5048B trigger, already scaled to 0-100% by
    // the ESP32. Only present when the frame has 8 bytes — older
    // firmware sending 7-byte frames just won't publish this.
    if (frame.can_dlc >= 8) {
      auto trigger_msg = std_msgs::msg::Float64{};
      trigger_msg.data = static_cast<double>(frame.data[7]);
      trigger_pub_->publish(trigger_msg);
    }
  }

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr trigger_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  int sock_{-1};
  std::array<double, 4> quat_{};      // [qx, qy, qz, qw], filled in from two CAN frames
  std::array<bool, 2>   received_{};  // tracks whether each half has arrived yet
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotCanReceiverNode>());
  rclcpp::shutdown();
  return 0;
}