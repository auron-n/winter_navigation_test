#pragma once

/**
 * @file path_planner_node.hpp
 * @brief A*などを使った経路作成
 * 
 * A*などを使った経路作成
 * 入力: /amcl_pose (geometry_msgs::msg::PoseWithCovarianceStamped), /costmap（nav_msgs::msg::OccupancyGrid), /goal_pose(geometry_msgs::msg::PoseStamped)
 * 出力: /plan (nav_msgs::msg::Path)
 */

#include <memory>
#include <optional>
#include <vector>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/utils.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace winter_navigation_test {

namespace au_navigation {

class AuPathPlannerNode : public rclcpp::Node {
public:
    explicit AuPathPlannerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~AuPathPlannerNode() override = default;

    /**
     * @brief コストマップコールバック (テストからも利用可能)
     */
    void Costmap(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
private:
    /**
     * @brief パラメーターの再設定
     */
    void declareParameters();

    /**
     * @brief /amcl_pose のコールバック
     */
    void amclPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped msg);

    /**
     * @brief /map のコールバック
     */
    void mapCallback(const nav_msgs::msg::OccupancyGrid msg);

    /**
     * @brief /goal_pose のコールバック
     */
    void goalPoseCallback(const geometry_msgs::msg::PoseStamped msg);

    /**
     * @brief A*探索
     */
    std::vector<std::pair<int, int>> aStarSearch();

    /**
     * @brief グリッドのインデックス (gx, gy) を算出
     *
     * @param wx ワールド座標wx
     * @param wy ワールド座標wy
     * @return std::pair<int, int> グリッドのインデックス
     */
    std::pair<int, int> worldToGrid(double wx, double wy) const;

    /**
     * @brief ワールド座標 (wx, wy) を算出
     *
     * @param gx グリッドのインデックスgx
     * @param gy グリッドのインデックスgy
     * @return std::pair<double, double> ワールド座標 (wx, wy)
     */
    std::pair<double, double> gridToWorld(int gx, int gy) const;


};

}

}