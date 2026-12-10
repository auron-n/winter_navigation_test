#pragma once

/**
 * @file au_slam_node.hpp
 * @brief 練習用SLAM
 * 
 * 基本的なAMCLの実装
 * 入力：/odom（nav_msgs::msg::Odometry）, /scan（sensor_msgs::msg::LaserScan）, /map（nav_msgs::msg::OccupancyGrid）, /initialpose(geometry_msgs::msg::PoseWithCovarianceStamped)
 * 出力：/amcl_pose (geometry_msgs::msg::PoseWithCovarianceStamped), /particle_cloud (visualization_msgs::msg::Marker)
 * 
 * 1. 基本/odomを使い、大体の位置を計算
 * 2. lidarのデータが来て、/odomが一定値以上変わっていたら、計算開始
 * 3. /odomでの予想位置の周辺にパーティクルをばらまく
 * 4. その中で一番近いと思われる場所をliderのデータをもとに計算
 * 5. 何秒かごとに位置を出力
 */

#include <memory>
#include <vector>
#include <string>
#include <random>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <eigen3/Eigen/Dense>

namespace winter_navigation_test {

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

struct Particle {
    Pose2D pose;
    double weight = 1.0;
};

class AuAmclNode : public rclcpp::Node {
public:
    explicit AuAmclNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~AuAmclNode() override = default;
private:
    /**
     * @brief パラメーターの再設定
     */
    void declareParameters();

    /**
     * @brief /odom のコールバック
     * @param msg /odom (nav_msgs::msg::Odometry::SharedPtr)
     */
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr);

    /**
     * @brief /scan のコールバック
     * @param msg /scan (sensor_msgs::msg::LaserScan::SharedPtr)
     */
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

    /**
     * @brief /map のコールバック
     * @param msg /map（nav_msgs::msg::OccupancyGrid::SharedPtr）
     */
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    /**
     * @brief /initialpose のコールバック
     * @param msg /initialpose (geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr)
     */
    void initialposeCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

    /**
     * @brief /amcl_poseの出力
     */
    void publishPose(const rclcpp::Time & stamp);

    /**
     * @brief /particle_cloudの出力
     */
    void publishParticles(const rclcpp::Time & stamp);

    /**
     * @brief Transformの出力
     */
    void publishTransform(const rclcpp::Time & stamp);

    /**
     * @brief lidarのデータをもとにした位置の補正
     * @param odom_pose /odomによるロボットの位置
     * @param scan lidarのデータ
     */
    void correctionPose();

    /**
     * @brief particleの初期化
     * @param x 初期X座標
     * @param y 初期Y座標
     * @param yaw 初期YAW
     * @param std_x ずらすX
     * @param std_y ずらすY
     * @param std_yaw ずらすYAW
     */
    void initParticles(double x, double y, double yaw, double std_x, double std_y, double std_yaw);

    /**
     * @brief パーティクルにばらつきを付ける
     * @param prev_odom 前のodom
     * @param curr_odom 今のodom
     */
    void motionUpdate(const Pose2D & prev_odom, const Pose2D & curr_odom);

    /**
     * @brief 
     */
    void computeLikelihoodField();

    /**
     * @brief 
     */
    void measurementUpdate(const sensor_msgs::msg::LaserScan::SharedPtr scan);

    /**
     * @brief パーティクルを新しく設置
     */
    void resampleParticles();

    /**
     * @brief パーティクルをもとに姿勢を算出
     */
    void updateEstimateAndTf();

    static double normalizeAngle(double angle);

    // インターフェース
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;

    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr particle_pub_;
    rclcpp::TimerBase::SharedPtr pose_timer_;
    rclcpp::TimerBase::SharedPtr particle_timer_;

    // tf2関連
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    //マップ
    nav_msgs::msg::OccupancyGrid map_;
    bool has_map_ = false;

    // odom
    Pose2D odom_pose_;
    Pose2D last_odom_pose_;
    Pose2D estimated_pose_;
    Pose2D map_to_odom_;
    bool has_odom_ = false;

    // 事前計算した尤度場マップ (0.0 ~ 1.0)
    std::vector<double> likelihood_field_;
    bool has_likelihood_field_ = false;

    // 観測・リサンプリング実行の移動しきい値（静止中の過剰収束を防止）
    Pose2D last_scan_odom_;
    bool has_last_scan_odom_ = false;
    double min_update_dist_ = 0.05;  // 観測更新距離
    double min_update_angle_ = 0.05; // 観測更新アングル

    // 尤度場観測モデルパラメータ
    double z_hit_ = 0.85;            // 正しい壁にヒットする確率の重み
    double z_rand_ = 0.15;           // ランダムノイズ（動的障害物等）の重み
    double sigma_hit_ = 0.15;        // 壁からの距離の標準偏差 [m]
    double max_occ_dist_ = 1.0;      // 距離計算を打ち切る最大距離 [m]
    int laser_beam_step_ = 5;        // 使用するレーザー光線の間引き間隔（高速化用）

    // パーティクル群と乱数生成器
    std::vector<Particle> particles_;
    std::mt19937 rng_;

    // パラメーター
    int num_particles_ = 500;
    double init_x_ = 0.0;
    double init_y_ = 0.0;
    double init_yaw_ = 0.0;
    double init_std_x_ = 0.25;
    double init_std_y_ = 0.25;
    double init_std_yaw_ = 0.20;

    //フレームID
    std::string map_frame_ = "map";
    std::string odom_frame_ = "odom";
    std::string base_frame_ = "base_footprint";

    // オドメトリ動作モデルノイズ係数 (alpha1~alpha4)
    double alpha1_ = 0.15; // 回転 -> 回転ノイズ
    double alpha2_ = 0.10; // 並進 -> 回転ノイズ
    double alpha3_ = 0.15; // 並進 -> 並進ノイズ
    double alpha4_ = 0.10; // 回転 -> 並進ノイズ

    // ロボットの移動方式フラグ (false: 差動二輪 / true: 全方向移動・メカナム等)
    bool is_holonomic_ = false;
};

}