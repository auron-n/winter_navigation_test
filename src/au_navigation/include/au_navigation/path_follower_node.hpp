#pragma once

/**
 * @file path_follower_node.hpp
 * @brief 作成したパスをもとにTwistを出力するノード
 * 
 * パスに従い/cmd_velを出力
 * 入力: /path(nav_msgs::msg::Path)
 * 出力: /cmd_vel (geometry_msgs::msg::Twist)
 */

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace winter_navigation_test {

namespace au_navigation {

class PathFollowerNode : public rclcpp::Node
{
public:
    explicit PathFollowerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~PathFollowerNode() override = default;
private:
    struct SpeedPoint {
        double x;
        double y;
        double distance;
        double speed;
        double time;
    };

    struct Projection {
        double distance;
        double error;
    };

    void declareParameters();

    void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg);
    void onTimer();
    void stop();
    Projection project(double x, double y) const;
    SpeedPoint sample(double distance) const;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr speed_path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::vector<SpeedPoint> path_;
    std::string map_frame_;
    std::string base_frame_;
    double progress_ = 0.0;
    double command_vx_world_ = 0.0;
    double command_vy_world_ = 0.0;
    double command_ax_world_ = 0.0;
    double command_ay_world_ = 0.0;
    double command_yaw_rate_ = 0.0;
    double heading_target_ = 0.0;
    bool heading_locked_ = false;
    std::chrono::steady_clock::time_point last_control_;

    double control_rate_;
    double max_speed_;
    double max_acceleration_;
    double max_deceleration_;
    double max_jerk_;
    double max_lateral_acceleration_;
    double curvature_window_;
    double max_angular_speed_;
    double max_angular_acceleration_;
    double heading_gain_;
    std::string heading_mode_;
    double wheel_radius_;
    double wheel_center_distance_;
    double max_wheel_angular_speed_;
    std::vector<double> wheel_mount_angles_deg_;
    double min_lookahead_;
    double max_lookahead_;
    double lookahead_gain_;
    double goal_tolerance_;
    double goal_approach_speed_;
    double max_path_error_;
    double max_pose_age_;
};

}

}