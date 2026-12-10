#pragma once

/**
 * @file au_slam_node.hpp
 * @brief 練習用SLAM
 * 
 * 基本的なSLAMの実装
 * 入力：/odom（nav_msgs::msg::Odometry）, /scan（sensor_msgs::msg::LaserScan）
 * 出力：/map（nav_msgs/msg/OccupancyGrid）
 */

#include <memory>
#include <vector>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <eigen3/Eigen/Dense>

namespace winter_navigation_test {

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

class AuSlamNode : public rclcpp::Node {
public:
    explicit AuSlamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~AuSlamNode() override = default;

private:
    /**
     * @brief パラメーターの再設定
     */
    void declareParameters();

    /**
     * @brief /map 用タイマーのコールバック
     */
    void mapTimerCallback();

    /**
     * @brief /odom のコールバック
     * @param msg /odomのデータ（nav_msgs::msg::Odometry::SharedPtr）
     */
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

    /**
     * @brief /scan のコールバック
     * @param msg /scanのデータ（sensor_msgs::msg::LaserScan::SharedPtr）
     */
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

    /**
     * @brief スキャンマッチングによる自己位置補正
     */
    Pose2D scanMatch(const Pose2D & initial_pose, const sensor_msgs::msg::LaserScan::SharedPtr scan);

    /**
     * @brief 地図の更新
     * @param robot_pose ロボットの位置
     * @param scan lidarのデータ
     */
    void updateMap(const Pose2D & robot_pose, const sensor_msgs::msg::LaserScan::SharedPtr & scan);

    /**
     * @brief (x0, y0)から(x1, y1)までを通行可能にする
     * @param x0 ロボットX座標
     * @param y0 ロボットY座標
     * @param x1 当たったX座標
     * @param y1 当たったY座標
     */
    void raytrace(int x0, int y0, int x1, int y1);

    /**
     * @brief ワールド座標からグリッド座標に変換
     * @param wx ワールドX座標
     * @param wy ワールドY座標
     * @return std::pair<double, double>
     */
    std::pair<int, int> worldToGrid(double wx, double wy);

    /**
     * @brief グリッド座標からワールド座標に変換
     * @param gx グリッドX座標
     * @param gy グリッドY座標
     * @return std::pair<int, int>
     */
    std::pair<double, double> gridToWorld(int gx, int gy);

    /**
     * @brief マップを送る
     */
    void publishMap();

    /**
     * @brief 姿勢を送る
     */
    void publishTransform(const rclcpp::Time & stamp);

    // インターフェース
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mark_pub_;
    rclcpp::TimerBase::SharedPtr map_timer_;

    // tf2関連
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // 姿勢管理
    Pose2D odom_pose_; // /odom から得た最新の生の姿勢
    Pose2D map_to_odom_; // 自己位置推定で求めた map -> odom の補正量
    bool has_odom_ = false; // odomを持っているかどうか

    // 地図が初期化済み（一回以上描画済み）かどうか
    bool has_map_ = false;

    // 占有格子地図データ（対数オッズで保持）
    double map_resolution_ = 0.05;  // [m/cell]
    int map_width_ = 400;           // [cells] (20m)
    int map_height_ = 400;          // [cells] (20m)
    double map_origin_x_ = -10.0;   // [m]
    double map_origin_y_ = -10.0;   // [m]
    std::vector<double> log_odds_map_;

    // 対数オッズ更新パラメータ
    double log_odds_occ_ = 0.85;    // 障害物観測時の加算値
    double log_odds_free_ = -0.4;   // 通過空間観測時の減算値
    double log_odds_min_ = -5.0;
    double log_odds_max_ = 5.0;

    //スキャンマッチング
    Pose2D last_update_odom_;
    double min_travel_distance_ = 0.05;
    double min_travel_angle_    = 0.05;
    double xy_range = 0.10;
    double xy_step = 0.025;
    double yaw_range = 0.12;
    double yaw_step = 0.02;

    // フレームID
    std::string map_frame_ = "map";
    std::string odom_frame_ = "odom";
    std::string base_frame_ = "base_footprint";
};

};