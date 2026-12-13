#pragma once

/**
 * @file costmap_generator_node.hpp
 * @brief /mapを膨張させた/costmapを出力するノード
 * 
 * 入力: /map(nav_msgs::msg::OccupancyGrid)
 * 出力: /costmap(nav_msgs::msg::OccupancyGrid)
 */

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <vector>
#include <string>

namespace winter_navigation_test {

namespace au_navigation {

class CostmapGeneratorNode : public rclcpp::Node 
{
public:
    explicit CostmapGeneratorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~CostmapGeneratorNode() override = default;

private:
    /**
     * @brief パラメーターの再設定
     */
    void declareParameters();

    /**
     * @brief コストマップの作成＆出力
     */
    void generateAndPublishCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    /**
     * @brief /map のコールバック
     */
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    /**
     * @brief マップを膨張させる
     * @param costmap_msg このマップに動作をする
     */
    void applyInflation(nav_msgs::msg::OccupancyGrid& costmap_msg);

    // インターフェース
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;

    // グリッドマップパラメータ
    double resolution_; // [m/cells]
    int map_width_; // [cells]
    int map_height_; // [cells]
    double map_origin_x_; // [m]
    double map_origin_y_; // [m]

    // 膨張コスト（インフレーション）パラメータ
    double robot_radius_;       // ロボットの物理半径 [m]
    double inflation_margin_;   // 膨張マージン（グラデーション領域）[m]
    double cost_scale_factor_;  // コストによるマージン変化の度合い（0.0 ~ 2.0程度）
};

}

}