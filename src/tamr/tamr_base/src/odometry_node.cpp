/// @file odometry_node.cpp
/// @brief joint_states ve imu/data_raw'dan odometri hesaplar; odom konusunu ve
///        odom -> base_footprint dönüşümünü yayınlar.

#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "tamr_base/odometry.hpp"

using sensor_msgs::msg::Imu;
using sensor_msgs::msg::JointState;

class OdometryNode : public rclcpp::Node {
public:
    OdometryNode()
        : Node("odometry"),
          odometry_(declare_parameter<double>("wheel_radius"),
                    declare_parameter<double>("wheel_separation")),
          wheel_joints_(declare_parameter<std::vector<std::string>>("wheel_joints")),
          odom_frame_(declare_parameter("odom_frame", "odom")),
          base_frame_(declare_parameter("base_frame", "base_footprint")),
          tf_(*this),
          synchronizer_(10)
    {
        if (wheel_joints_.size() != 2) {
            throw std::invalid_argument("wheel_joints: sol ve sağ, iki eklem adı olmalı");
        }
        odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        joint_states_.subscribe(this, "joint_states");
        if (declare_parameter("use_imu", true)) {
            // Sürücü ikisini aynı ölçümden, aynı damgayla yayınlar
            imu_.subscribe(this, "imu/data_raw");
            synchronizer_.connectInput(joint_states_, imu_);
            synchronizer_.registerCallback(std::bind(
                &OdometryNode::update, this, std::placeholders::_1, std::placeholders::_2));
        } else {
            joint_states_.registerCallback(std::function<void(const JointState::ConstSharedPtr&)>(
                [this](const JointState::ConstSharedPtr& joints) { update(joints, nullptr); }));
        }
    }

private:
    void update(const JointState::ConstSharedPtr& joints, const Imu::ConstSharedPtr& imu)
    {
        const auto left = position(*joints, wheel_joints_[0]);
        const auto right = position(*joints, wheel_joints_[1]);
        if (!left || !right) {
            return;  // başka eklemlerin (kol, kapak...) iletisi
        }
        odometry_.update(*left, *right, rclcpp::Time(joints->header.stamp).seconds(),
                         imu ? std::optional(imu->angular_velocity.z) : std::nullopt);
        publish(joints->header.stamp);
    }

    static std::optional<double> position(const JointState& joints, const std::string& name)
    {
        for (std::size_t i = 0; i < joints.name.size() && i < joints.position.size(); ++i) {
            if (joints.name[i] == name) {
                return joints.position[i];
            }
        }
        return std::nullopt;
    }

    void publish(const builtin_interfaces::msg::Time& stamp)
    {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = base_frame_;
        odom.pose.pose.position.x = odometry_.x();
        odom.pose.pose.position.y = odometry_.y();
        odom.pose.pose.orientation.z = std::sin(odometry_.yaw() / 2.0);
        odom.pose.pose.orientation.w = std::cos(odometry_.yaw() / 2.0);
        odom.twist.twist.linear.x = odometry_.linear();
        odom.twist.twist.angular.z = odometry_.angular();
        // Köşegen: x, y, z, yatış, yunuslama, sapma. Düzlemde ölçülmeyenler çok belirsizdir
        const double variance[6] = {1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2};
        for (std::size_t i = 0; i < 6; ++i) {
            odom.pose.covariance[i * 7] = variance[i];
            odom.twist.covariance[i * 7] = variance[i];
        }
        odom_->publish(odom);

        geometry_msgs::msg::TransformStamped transform;
        transform.header = odom.header;
        transform.child_frame_id = base_frame_;
        transform.transform.translation.x = odometry_.x();
        transform.transform.translation.y = odometry_.y();
        transform.transform.rotation = odom.pose.pose.orientation;
        tf_.sendTransform(transform);
    }

    tamr_base::Odometry odometry_;
    std::vector<std::string> wheel_joints_;
    std::string odom_frame_;
    std::string base_frame_;
    tf2_ros::TransformBroadcaster tf_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    message_filters::Subscriber<JointState> joint_states_;
    message_filters::Subscriber<Imu> imu_;
    message_filters::TimeSynchronizer<JointState, Imu> synchronizer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdometryNode>());
    rclcpp::shutdown();
    return 0;
}
