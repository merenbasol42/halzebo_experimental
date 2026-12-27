/// @file base_driver.cpp
/// @brief MCU'nun seri portu ile ROS 2 arasındaki sürücü (protokol: tamr_protocol/protocol.h).
///
///   cmd_vel (Twist)              -> MCU
///   MCU -> joint_states          tekerleklerin açısı ve hızı
///          imu/data_raw          jiroskop ve ivmeölçer
///          /diagnostics          bağlantı, acil durdurma, bozuk çerçeveler
///
/// Odometri burada değil, bu konuları dinleyen odometry düğümünde hesaplanır. Portun
/// arkasında gerçek kart mı simülasyon mu olduğu bilinmez.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "tamr_base/mcu_state.hpp"
#include "tamr_base/serial_port.hpp"
#include "tamr_protocol/protocol.h"

using namespace std::chrono_literals;

class BaseDriver : public rclcpp::Node {
public:
    BaseDriver()
        : Node("base_driver"),
          port_(declare_parameter<std::string>("port")),
          radians_per_tick_(2.0 * M_PI / declare_parameter<double>("ticks_per_rev")),
          wheel_joints_(declare_parameter<std::vector<std::string>>("wheel_joints")),
          imu_frame_(declare_parameter<std::string>("imu_frame")),
          diagnostics_(this)
    {
        if (wheel_joints_.size() != 2) {
            throw std::invalid_argument("wheel_joints: sol ve sağ, iki eklem adı olmalı");
        }
        joint_states_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
        imu_ = create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 10);
        cmd_vel_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 1, [this](const geometry_msgs::msg::Twist& twist) { send(twist); });
        diagnostics_.setHardwareID("tamr MCU");
        diagnostics_.add("MCU", this, &BaseDriver::diagnose);
        // Simülasyon saati değil gerçek saat: port, Gazebo duraklatılmışken de dinlenir
        timer_ = create_wall_timer(2ms, [this] { receive(); });
    }

private:
    bool ensure_open()
    {
        if (port_.is_open()) {
            return true;
        }
        if (!port_.open()) {
            RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 5000,
                                 "MCU'nun seri portu bekleniyor: %s", port_.path().c_str());
            return false;
        }
        parser_ = {};
        status_.reset();
        RCLCPP_INFO(get_logger(), "MCU'nun portu açıldı: %s", port_.path().c_str());
        return true;
    }

    void send(const geometry_msgs::msg::Twist& twist)
    {
        if (!ensure_open()) {
            return;
        }
        if (status_ && status_->protocol_version != PROTOCOL_VERSION) {
            return;  // komutu yanlış anlayabilir; receive_status uyarıyor
        }
        const velocity_message_t message{
            static_cast<float>(twist.linear.x), static_cast<float>(twist.angular.z)};
        std::uint8_t frame[FRAME_MAX_SIZE];
        const std::size_t size = frame_encode(MESSAGE_VELOCITY, &message, sizeof(message), frame);
        if (!port_.write(frame, size)) {
            RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 1000, "MCU'ya komut yazılamadı");
        }
    }

    void receive()
    {
        if (!ensure_open()) {
            return;
        }
        std::uint8_t data[256];
        while (const std::size_t count = port_.read(data, sizeof(data))) {
            for (std::size_t i = 0; i < count; ++i) {
                if (!frame_push(&parser_, data[i])) {
                    continue;
                }
                state_message_t state;
                status_message_t status;
                if (frame_read(&parser_, MESSAGE_STATE, &state, sizeof(state))) {
                    receive_state(state);
                } else if (frame_read(&parser_, MESSAGE_STATUS, &status, sizeof(status))) {
                    receive_status(status);
                }
            }
        }
        if (!port_.is_open()) {
            RCLCPP_WARN(get_logger(), "MCU bağlantısı koptu");
        }
    }

    void receive_state(const state_message_t& state)
    {
        const rclcpp::Time received = now();
        if (received.nanoseconds() == 0) {
            return;  // simülasyon saati henüz gelmedi
        }
        last_state_ = steady_clock_.now();
        bool mcu_restarted = false;
        const rclcpp::Time stamp(
            clock_.stamp(state.time_us, received.nanoseconds(), mcu_restarted));
        const auto& ticks = ticks_.update(state.ticks, mcu_restarted);

        sensor_msgs::msg::JointState joints;
        joints.header.stamp = stamp;
        joints.name = wheel_joints_;
        for (std::size_t i = 0; i < 2; ++i) {
            joints.position.push_back(static_cast<double>(ticks[i]) * radians_per_tick_);
            joints.velocity.push_back(state.wheel_speed[i]);
        }
        joint_states_->publish(joints);

        if (status_ && status_->flags & STATUS_IMU_MISSING) {
            return;  // sıfırlar yayınlansa odometri robotu dönmüyor sanırdı
        }
        sensor_msgs::msg::Imu imu;
        imu.header.stamp = stamp;  // joint_states ile aynı: odometry ikisini damgayla eşler
        imu.header.frame_id = imu_frame_;
        imu.orientation_covariance[0] = -1.0;  // yönelim ölçülmüyor
        imu.angular_velocity.x = state.angular_velocity[0];
        imu.angular_velocity.y = state.angular_velocity[1];
        imu.angular_velocity.z = state.angular_velocity[2];
        imu.linear_acceleration.x = state.acceleration[0];
        imu.linear_acceleration.y = state.acceleration[1];
        imu.linear_acceleration.z = state.acceleration[2];
        imu_->publish(imu);
    }

    void receive_status(const status_message_t& status)
    {
        const bool estop = status.flags & STATUS_ESTOP;
        if (estop != (status_ && status_->flags & STATUS_ESTOP)) {
            RCLCPP_WARN(get_logger(), "Acil durdurma %s", estop ? "BASILI" : "bırakıldı");
        }
        if (status.flags & STATUS_IMU_MISSING) {
            RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, 5000,
                                  "MCU IMU'yu okuyamıyor; imu/data_raw yayınlanmıyor");
        }
        if (status.protocol_version != PROTOCOL_VERSION) {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), steady_clock_, 5000,
                "MCU protokolün %u. sürümünü konuşuyor, sürücü %u. sürümünü; komut yollanmıyor",
                status.protocol_version, PROTOCOL_VERSION);
        }
        status_ = status;
    }

    void diagnose(diagnostic_updater::DiagnosticStatusWrapper& report)
    {
        using Level = diagnostic_msgs::msg::DiagnosticStatus;
        report.add("Port", port_.path());
        report.add("Sürücünün aldığı bozuk çerçeve", parser_.bad_frames);
        if (status_) {
            report.add("MCU'nun aldığı bozuk çerçeve", status_->bad_frames);
        }
        if (!port_.is_open()) {
            report.summary(Level::ERROR, "Seri port açılamıyor");
        } else if (!last_state_ || steady_clock_.now() - *last_state_ > 1s) {
            report.summary(Level::ERROR, "MCU'dan ölçüm gelmiyor");
        } else if (!status_) {
            report.summary(Level::WARN, "MCU durumunu bildirmedi");
        } else if (status_->protocol_version != PROTOCOL_VERSION) {
            report.summary(Level::ERROR, "MCU protokolün başka bir sürümünü konuşuyor");
        } else if (status_->flags & STATUS_ESTOP) {
            report.summary(Level::WARN, "Acil durdurma basılı");
        } else if (status_->flags & STATUS_IMU_MISSING) {
            report.summary(Level::ERROR, "IMU okunamıyor");
        } else if (status_->flags & STATUS_COMMAND_TIMEOUT) {
            report.summary(Level::OK, "Komut bekleniyor");
        } else {
            report.summary(Level::OK, "Sürülüyor");
        }
    }

    tamr_base::SerialPort port_;
    double radians_per_tick_;
    std::vector<std::string> wheel_joints_;
    std::string imu_frame_;

    frame_parser_t parser_{};
    tamr_base::McuClock clock_;
    tamr_base::TickCounter ticks_;
    std::optional<status_message_t> status_;
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
    std::optional<rclcpp::Time> last_state_;

    diagnostic_updater::Updater diagnostics_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BaseDriver>());
    rclcpp::shutdown();
    return 0;
}
