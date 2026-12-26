/// @file edge_bridge.cpp
/// @brief Edge tarafı: MCU'nun seri portu ile ROS 2 arasındaki köprü.
///
/// cmd_vel'i MCU'ya iletir, MCU'nun odometrisini odom ve tf olarak yayınlar. Portun
/// arkasında Halzebo mu gerçek MCU mu olduğunu bilmez.

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "protocol.h"

using namespace std::chrono_literals;

class EdgeBridge : public rclcpp::Node {
public:
    EdgeBridge()
        : Node("edge_bridge"),
          port_(declare_parameter<std::string>("port")),
          odom_frame_(declare_parameter("odom_frame", "odom")),
          base_frame_(declare_parameter("base_frame", "base_footprint")),
          tf_(*this)
    {
        odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        cmd_vel_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 1, [this](const geometry_msgs::msg::Twist& twist) { send(twist); });
        // Simülasyon saati değil gerçek saat: port, Gazebo duraklatılmışken de dinlenir
        timer_ = create_wall_timer(2ms, [this] { receive(); });
    }

    ~EdgeBridge() override { close_port(); }

private:
    /// Port yoksa (Gazebo henüz açılmadı, kablo takılı değil) her çağrıda yeniden dener.
    bool ensure_open()
    {
        if (fd_ >= 0) {
            return true;
        }
        fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        termios settings{};
        if (fd_ < 0 || tcgetattr(fd_, &settings) != 0) {
            close_port();
            RCLCPP_WARN_THROTTLE(
                get_logger(), steady_clock_, 5000, "MCU'nun seri portu bekleniyor: %s", port_.c_str());
            return false;
        }
        cfmakeraw(&settings);
        cfsetspeed(&settings, B115200);
        tcsetattr(fd_, TCSANOW, &settings);
        tcflush(fd_, TCIFLUSH);  // biz yokken birikmiş eski iletiler
        parser_ = {};
        RCLCPP_INFO(get_logger(), "MCU'ya bağlanıldı: %s", port_.c_str());
        return true;
    }

    void close_port()
    {
        if (fd_ >= 0) {
            close(fd_);
        }
        fd_ = -1;
    }

    void send(const geometry_msgs::msg::Twist& twist)
    {
        if (!ensure_open()) {
            return;
        }
        const velocity_message_t message{
            static_cast<float>(twist.linear.x), static_cast<float>(twist.angular.z)};
        std::uint8_t frame[FRAME_MAX_SIZE];
        const std::size_t size = frame_encode(MESSAGE_VELOCITY, &message, sizeof(message), frame);
        if (write(fd_, frame, size) != static_cast<ssize_t>(size)) {
            RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 1000, "MCU'ya komut yazılamadı");
        }
    }

    void receive()
    {
        if (!ensure_open()) {
            return;
        }
        std::uint8_t data[256];
        ssize_t count;
        while ((count = read(fd_, data, sizeof(data))) > 0) {
            for (ssize_t i = 0; i < count; ++i) {
                odometry_message_t message;
                if (frame_push(&parser_, data[i]) &&
                    frame_read(&parser_, MESSAGE_ODOMETRY, &message, sizeof(message))) {
                    publish(message);
                }
            }
        }
        if (count == 0 || (errno != EAGAIN && errno != EINTR)) {
            RCLCPP_WARN(get_logger(), "MCU bağlantısı koptu");
            close_port();
        }
    }

    void publish(const odometry_message_t& message)
    {
        // Zaman damgası iletinin geldiği andır: MCU saati ile ROS saati eşlenmiyor
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = now();
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = base_frame_;
        odom.pose.pose.position.x = message.x;
        odom.pose.pose.position.y = message.y;
        odom.pose.pose.orientation.z = std::sin(message.yaw / 2.0);
        odom.pose.pose.orientation.w = std::cos(message.yaw / 2.0);
        odom.twist.twist.linear.x = message.linear;
        odom.twist.twist.angular.z = message.angular;
        odom_->publish(odom);

        geometry_msgs::msg::TransformStamped transform;
        transform.header = odom.header;
        transform.child_frame_id = base_frame_;
        transform.transform.translation.x = message.x;
        transform.transform.translation.y = message.y;
        transform.transform.rotation = odom.pose.pose.orientation;
        tf_.sendTransform(transform);
    }

    std::string port_;
    std::string odom_frame_;
    std::string base_frame_;
    int fd_ = -1;
    frame_parser_t parser_{};
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
    tf2_ros::TransformBroadcaster tf_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EdgeBridge>());
    rclcpp::shutdown();
    return 0;
}
