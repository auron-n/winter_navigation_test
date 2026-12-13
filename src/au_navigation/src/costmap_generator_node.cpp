/**
 * @file costmap_generator_node.hpp
 * @brief /mapを膨張させた/costmapを出力するノード
 * 
 * 入力: /map(nav_msgs::msg::OccupancyGrid)
 * 出力: /costmap(nav_msgs::msg::OccupancyGrid)
 */

#include "au_navigation/costmap_generator_node.hpp"
#include <cmath>
#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

namespace winter_navigation_test {

namespace au_navigation {

CostmapGeneratorNode::CostmapGeneratorNode(const rclcpp::NodeOptions & options)
    : Node("costmap_generator_node", options)
{
    declareParameters();

    rclcpp::QoS map_qos(1);
    map_qos.transient_local();
    map_qos.reliable();

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos, std::bind(&CostmapGeneratorNode::mapCallback, this, std::placeholders::_1));

    costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/costmap", map_qos);
}

void CostmapGeneratorNode::declareParameters() 
{
    robot_radius_ = this->declare_parameter("robot_radius", 0.35);
    inflation_margin_ = this->declare_parameter("inflation_margin", 0.5);
    cost_scale_factor_ = this->declare_parameter("cost_scale_factor", 1.0);
}

void CostmapGeneratorNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    // 横流し
    generateAndPublishCostmap(msg);
}

void CostmapGeneratorNode::generateAndPublishCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    if (msg->data.empty()){
        RCLCPP_WARN(this->get_logger(), "Map is empty.");
        return;
    }

    nav_msgs::msg::OccupancyGrid costmap_msg;
    // 受信した /map のメタデータ（サイズ・解像度・原点）をそのまま引き継ぐ
    resolution_   = msg->info.resolution;
    map_width_    = static_cast<int>(msg->info.width);
    map_height_   = static_cast<int>(msg->info.height);
    map_origin_x_ = msg->info.origin.position.x;
    map_origin_y_ = msg->info.origin.position.y;

    costmap_msg.header.stamp = this->now();
    costmap_msg.header.frame_id = msg->header.frame_id.empty() ? "map" : msg->header.frame_id;
    costmap_msg.info = msg->info;
    costmap_msg.data = msg->data;

    applyInflation(costmap_msg);

    costmap_pub_->publish(costmap_msg);
    RCLCPP_INFO(this->get_logger(), "Published Costmap (%dx%d)", map_width_, map_height_);
}

void CostmapGeneratorNode::applyInflation(nav_msgs::msg::OccupancyGrid& costmap_msg)
{
    if (robot_radius_ <= 0.0 && inflation_margin_ <= 0.0) {
        return;
    }

    struct SourceCell {
        int x;
        int y;
        int cost;
    };
    std::vector<SourceCell> obstacle_cells;

    for (int y = 0; y < map_height_; ++y) {
        for (int x = 0; x < map_width_; ++ x) {
            int8_t raw = costmap_msg.data[y * map_width_ + x];
            if (raw > 0) {
                obstacle_cells.push_back({x, y, static_cast<int>(raw)});
            }
        }
    }

    std::vector<int8_t> inflated_data = costmap_msg.data;

    for (const auto& source : obstacle_cells) {
        // コストに応じたマージン率の計算(0 ~ 100.0)
        double cost_ratio = static_cast<double>(source.cost) / 100.0;

        // cost_scale_factor_ に高コストほどマージンが広がる
        double scaled_margin = inflation_margin_ * (1.0 - cost_scale_factor_ * (1.0 - cost_ratio));
        scaled_margin = std::max(0.0, scaled_margin); //負の値を防ぐ

        double effective_total_radius = robot_radius_ + scaled_margin;
        int radius_cells = static_cast<int>(std::ceil(effective_total_radius / resolution_));

        int min_x = std::max(0, source.x - radius_cells);
        int max_x = std::min(map_width_ - 1, source.x + radius_cells);
        int min_y = std::max(0, source.y - radius_cells);
        int max_y = std::min(map_height_ - 1, source.y + radius_cells);

        for (int y = min_y; y <= max_y; ++y) {
            for (int x = min_x; x <= max_x; ++x) {
                int dx = x - source.x;
                int dy = y - source.y;
                double dist = std::hypot(dx, dy) * resolution_;

                int calculated_cost = 0;
                if (dist <= robot_radius_) {
                    calculated_cost = 100; // ロボット物理半径
                } else if (dist <= effective_total_radius && scaled_margin > 0.0) {
                    // 個別の scaled_margin に基づいてグラデーションコストを計算
                    double ratio = (effective_total_radius - dist) / scaled_margin;
                    calculated_cost = std::clamp(static_cast<int>(ratio * 99.0), 1, 99);
                } else {
                    continue;
                }

                int idx = y * map_width_ + x;
                if (calculated_cost > static_cast<int>(inflated_data[idx])) {
                    inflated_data[idx] = static_cast<int8_t>(calculated_cost);
                }
            }
        }
    }

    costmap_msg.data = std::move(inflated_data);
}

}

}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<winter_navigation_test::au_navigation::CostmapGeneratorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}