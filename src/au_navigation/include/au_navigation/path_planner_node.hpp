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

struct AStarNode {
    int x;
    int y;

    double g;
    double h;
    double f;
};

class PathPlannerNode : public rclcpp::Node 
{
public:
    explicit PathPlannerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~PathPlannerNode() override = default;

private:
    /**
     * @brief パラメーターの再設定
     */
    void declareParameters();

    /**
     * @brief tfから座標を取る
     */
    bool getRobotPose();

    /**
     * @brief /map のコールバック
     */
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr grid_msg);

    /**
     * @brief /goal_pose のコールバック
     */
    void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    /**
     * @brief グリッドのインデックス (gx, gy) を算出
     *
     * @param wx ワールド座標wx
     * @param wy ワールド座標wy
     * @return std::pair<int, int> グリッドのインデックス
     */
    std::pair<int, int> worldToGrid(double wx, double wy);

    /**
     * @brief ワールド座標 (wx, wy) を算出
     *
     * @param gx グリッドのインデックスgx
     * @param gy グリッドのインデックスgy
     * @return std::pair<double, double> ワールド座標 (wx, wy)
     */
    std::pair<double, double> gridToWorld(int gx, int gy);

    /**
     * @brief 座標が範囲内に収まっているかをcheckする関数
     * @param x グリッドX座標
     * @param y グリッドY座標 
     * @return true 収まっている
     * @return false 範囲外
     */
    bool isInsideGrid(int x, int y);

    /**
     * @brief 座標が通行可能かチェックする関数（100未満を通行可能と判定）
     * @param x グリッドX座標
     * @param y グリッドY座標
     * @return true 通行可能
     * @return false 通行不可能
     */
    bool isPassable(int x, int y);

    /**
     * @brief grid座標を1次元indexに変換する関数
     * @param x グリッドX座標
     * @param y グリッドY座標
     * @return std::size_t 1次元index
     */
    std::size_t gridIndex(int x, int y) const;

    /**
     * @brief 指定セルから最も近い通行可能セルを探す関数 (max_radius_cells内)
     * @param x 指定X座標
     * @param y 指定Y座標
     * @param max_radius_cells 探す最大の半径（グリッドの値）
     * @return std::optional<std::pair<int, int>> 最も近い通行可能セル
     */
    std::optional<std::pair<int, int>> findNearestPassable(int x, int y, int max_radius_cells);

    /**
     * @brief A*探索
     * @param start_x スタートグリッドX座標
     * @param start_y スタートグリッドY座標
     * @param goal_x ゴールグリッドX座標
     * @param goal_y ゴールグリッドY座標
     * @return std::vector<std::pair<int, int>> グリッドの座標を集めたパス
     */
    std::vector<std::pair<int, int>> aStar(int start_x, int start_y, int goal_x, int goal_y);

    /**
     * @brief B-spline
     * @param path A*探索で作られたパス
     * @return std::vector<std::pair<int, int>> 滑らかになったパス
     */
    std::vector<std::pair<double, double>> bsplineSmoothPath(
        const std::vector<std::pair<int, int>>& path
    );

    // b-spline関係
    std::vector<std::pair<double, double>> extractImportantPoints(
        const std::vector<std::pair<int, int>>& path
    );

    void simplifyPathRecursive(
        const std::vector<std::pair<double, double>>& points,
        int start,
        int end,
        double tolerance,
        std::vector<bool>& keep
    );

    double pointToLineDistance(
        const std::pair<double, double>& point,
        const std::pair<double, double>& line_start,
        const std::pair<double, double>& line_end
    );

    bool isSmoothPathValid(const std::vector<std::pair<double, double>>& path);

    double calculatePathLength(const std::vector<std::pair<double, double>>& path);

    double calculateCurvatureCost(const std::vector<std::pair<double, double>>& path);

    double calculateSmoothnessCost(const std::vector<std::pair<double, double>>& path);

    // パス上のサンプル点が通るコストマップ値の平均 (0.0〜1.0 に正規化)
    double calculateObstacleCost(const std::vector<std::pair<double, double>>& path);

    double calculateControlPointSmoothnessCost(
        const std::vector<std::pair<double, double>>& control_points
    );

    double calculatePathCost(
        const std::vector<std::pair<double, double>>& path,
        const std::vector<std::pair<double, double>>& control_points,
        double base_length,
        double base_curvature,
        double base_smoothness,
        double base_control_smoothness
    );

    std::vector<std::pair<double, double>> evaluateBSplinePath(
        const std::vector<std::pair<double, double>>& control_points
    );

    // インターフェース
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    // TF
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    // timer
    rclcpp::TimerBase::SharedPtr timer_;

    // A*が使用するCostmap（costmap_generator_node から受信した最新マップ）
    // 1次元配列 (index = y * width_ + x) で保持する
    std::vector<uint8_t> planning_grid_;

    // Frame / Topic names
    std::string map_frame_     = "map";
    std::string base_frame_    = "base_footprint";
    std::string costmap_topic_ = "costmap";
    std::string goal_topic_    = "/goal_pose";
    std::string path_topic_    = "/plan";

    // A*コスト
    double cost_factor_ = 0.05;

    // スタート/ゴールが通行不可セルにある場合に、最寄りの通行可能セルを探す半径 [m]
    // 0.0 にするとスナップしない
    double start_snap_radius_ = 0.5;
    double goal_snap_radius_  = 0.3;

    // B-spline parameters
    double bspline_length_weight_     = 1.0;
    double bspline_curvature_weight_  = 1.0;
    double bspline_smoothness_weight_ = 3.0;  // 滑らかさの程度を設定する関数

    // 障害物(膨張領域)への近さに対するペナルティの重み
    double bspline_obstacle_cost_weight_ = 150.0;

    int bspline_smoothing_iterations_ = 5;  // 何回平滑化を行うか

    double bspline_control_point_step_   = 0.05;
    int bspline_optimization_iterations_ = 20;
    int bspline_samples_per_segment_     = 10;

    // A*経路から重要点を抽出する際の閾値
    double bspline_turning_angle_threshold_ = 10.0;

    double bspline_simplification_tolerance_ = 0.10;

    // map information
    unsigned int width_ = 0;
    unsigned int height_ = 0;

    double resolution_ = 0.0;

    double origin_x_ = 0.0;
    double origin_y_ = 0.0;

    bool has_map_ = false;

    // Robot座標
    double robot_x_ = 0.0;
    double robot_y_ = 0.0;

    bool has_pose_ = false;

    // Goal座標
    double goal_x_ = 0.0;
    double goal_y_ = 0.0;
};

}

}