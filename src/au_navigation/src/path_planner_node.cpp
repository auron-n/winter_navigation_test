/**
 * @file path_planner_node.cpp
 * @brief A*などを使った経路作成
 * 
 * A*などを使った経路作成
 * 入力: /amcl_pose (geometry_msgs::msg::PoseWithCovarianceStamped), /map（nav_msgs::msg::OccupancyGrid), /goal_pose(geometry_msgs::msg::PoseStamped)
 * 出力: /plan (nav_msgs::msg::Path), /costmap
 */

#include "au_navigation/path_planner_node.hpp"

#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

namespace winter_navigation_test {

namespace au_navigation {

}

}

int main(int argc, char ** argv) 
{
    rclcpp::init(argc, argv);
    auto node =std::make_shared<winter_navigation_test::au_navigation::AuPathPlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}