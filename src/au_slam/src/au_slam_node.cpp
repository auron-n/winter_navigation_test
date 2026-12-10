/**
 * @file au_slam_node.hpp
 * @brief 練習用SLAM
 * 
 * 基本的なSLAMの実装
 * 入力：/odom（nav_msgs::msg::Odometry）, /scan（sensor_msgs::msg::LaserScan）
 * 出力：/map（nav_msgs/msg/OccupancyGrid）
 */

#include "au_slam/au_slam_node.hpp"
#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

namespace winter_navigation_test {

AuSlamNode::AuSlamNode(const rclcpp::NodeOptions & options)
    : Node("au_slam_node", options)
{
    // 1. YAMLパラメーターの宣言読み込み
    declareParameters();

    // 2. 占有格子地図の初期化（0.0 = 道領域 / 確率0.5）
    log_odds_map_.resize(map_width_ * map_height_, 0.0);

    // 3. TF2 バッファ・リスナー・ブロードキャスタの初期化
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    // 4. Subscriberの作成
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, std::bind(&AuSlamNode::odomCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10, std::bind(&AuSlamNode::scanCallback, this, std::placeholders::_1));

    // 5. Publisherの作成（map_saver_cliやRviz2ように transient_local を設定）
    rclcpp::QoS map_qos(rclcpp::KeepLast(1));
    map_qos.transient_local();
    map_qos.reliable();
    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos);
    
    mark_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/slam_markers", 10);

    // 6. 定期的な地図配信タイマー
    map_timer_ = this->create_wall_timer(
        1000ms, std::bind(&AuSlamNode::mapTimerCallback, this));

    RCLCPP_INFO(this->get_logger(), "AuSlam Node initialized. Map size: %d, %d (res: %.2fm)",
        map_width_, map_height_, map_resolution_);
};

void AuSlamNode::declareParameters()
{
    map_resolution_ = this->declare_parameter<double>("map_resolution", map_resolution_);
    map_width_      = this->declare_parameter<int>("map_width", map_width_);
    map_height_     = this->declare_parameter<int>("map_height", map_height_);
    map_origin_x_   = this->declare_parameter<double>("map_origin_x", map_origin_x_);
    map_origin_y_   = this->declare_parameter<double>("map_origin_y", map_origin_y_);

    log_odds_occ_   = this->declare_parameter<double>("log_odds_occ", log_odds_occ_);
    log_odds_free_  = this->declare_parameter<double>("log_odds_free", log_odds_free_);
    log_odds_min_   = this->declare_parameter<double>("log_odds_min", log_odds_min_);
    log_odds_max_   = this->declare_parameter<double>("log_odds_max", log_odds_max_);

    map_frame_      = this->declare_parameter<std::string>("map_frame", map_frame_);
    odom_frame_     = this->declare_parameter<std::string>("odom_frame", odom_frame_);
    base_frame_     = this->declare_parameter<std::string>("base_frame", base_frame_);

    min_travel_distance_ = this->declare_parameter<double>("min_travel_distance", min_travel_distance_);
    min_travel_angle_ = this->declare_parameter<double>("min_travel_angle", min_travel_angle_);
    xy_range        = this->declare_parameter<double>("xy_range", xy_range);
    xy_step         = this->declare_parameter<double>("xy_step", xy_step);
    yaw_range       = this->declare_parameter<double>("yaw_range", yaw_range);
    yaw_step        = this->declare_parameter<double>("yaw_step", yaw_step);
}

void AuSlamNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    odom_pose_.x = msg->pose.pose.position.x;
    odom_pose_.y = msg->pose.pose.position.y;
    odom_pose_.yaw = tf2::getYaw(msg->pose.pose.orientation);
    has_odom_ = true;

    // map -> odom のTFを配信
    publishTransform(msg->header.stamp);
}

void AuSlamNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    if (!has_odom_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for /odom...");
        return;
    }

    if (has_map_) {
        double dx = odom_pose_.x - last_update_odom_.x;
        double dy = odom_pose_.y - last_update_odom_.y;
        double dist = std::hypot(dx, dy);
        double dyaw = std::abs(std::atan2(
            std::sin(odom_pose_.yaw - last_update_odom_.yaw),
            std::cos(odom_pose_.yaw - last_update_odom_.yaw)));

        // ほとんど動いていなければスキップ（静止中のドリフト防止）
        if (dist < min_travel_distance_ && dyaw < min_travel_angle_) {
            return;
        }
    }

    RCLCPP_INFO_ONCE(this->get_logger(),
    "Scan received! ranges size: %zu, min: %.2f, max: %.2f, odom: (%.2f, %.2f)",
    msg->ranges.size(), msg->range_min, msg->range_max, odom_pose_.x, odom_pose_.y);

    // map座標系における現在のロボット推定姿勢を計算
    // (map_to_odom_ と odom_pose_の合成)
    double cos_m = std::cos(map_to_odom_.yaw);
    double sin_m = std::sin(map_to_odom_.yaw);
    Pose2D predicted_pose;
    predicted_pose.x = map_to_odom_.x + (odom_pose_.x * cos_m - odom_pose_.y * sin_m);
    predicted_pose.y = map_to_odom_.y + (odom_pose_.x * sin_m + odom_pose_.y * cos_m);
    predicted_pose.yaw = std::atan2(
        std::sin(map_to_odom_.yaw + odom_pose_.yaw),
        std::cos(map_to_odom_.yaw + odom_pose_.yaw));

    Pose2D estimated_pose = predicted_pose;

    if (has_map_) {
        estimated_pose = scanMatch(predicted_pose, msg);

        double new_map_yaw = std::atan2(
            std::sin(estimated_pose.yaw - odom_pose_.yaw),
            std::cos(estimated_pose.yaw - odom_pose_.yaw));
        double cos_nm = std::cos(new_map_yaw);
        double sin_nm = std::sin(new_map_yaw);

        map_to_odom_.x = estimated_pose.x - (odom_pose_.x * cos_nm - odom_pose_.y * sin_nm);
        map_to_odom_.y = estimated_pose.y - (odom_pose_.x * sin_nm + odom_pose_.y * cos_nm);
        map_to_odom_.yaw = new_map_yaw;
    }

    // 占有格子地図の更新
    updateMap(estimated_pose, msg);
    last_update_odom_ = odom_pose_;
    has_map_ = true;
}

Pose2D AuSlamNode::scanMatch(const Pose2D & initial_pose, const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
    double dx = 0.0, dy = 0.0, dyaw = 0.0;
    try {
        geometry_msgs::msg::TransformStamped tf_base_to_scan = tf_buffer_->lookupTransform(
            base_frame_, scan->header.frame_id, tf2::TimePointZero);
        dx = tf_base_to_scan.transform.translation.x;
        dy = tf_base_to_scan.transform.translation.y;
        dyaw = tf2::getYaw(tf_base_to_scan.transform.rotation);
    } catch (const tf2::TransformException &) {
        return initial_pose;
    }

    // 点群を間引いて事前抽出（2本に1本）
    std::vector<std::pair<double, double>> local_points;
    double angle = scan->angle_min;
    for (size_t i = 0; i < scan->ranges.size(); i += 2, angle += scan->angle_increment * 2) {
        float r = scan->ranges[i];
        if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
            continue;
        }
        double lx = dx + r * std::cos(dyaw + angle);
        double ly = dy + r * std::sin(dyaw + angle);
        local_points.emplace_back(lx, ly);
    }

    if (local_points.empty()) {
        return initial_pose;
    }

    int min_gx = std::max(1, static_cast<int>((initial_pose.x - 5.0 - map_origin_x_) / map_resolution_));
    int max_gx = std::min(map_width_ - 2, static_cast<int>((initial_pose.x + 5.0 - map_origin_x_) / map_resolution_));
    int min_gy = std::max(1, static_cast<int>((initial_pose.y - 5.0 - map_origin_y_) / map_resolution_));
    int max_gy = std::min(map_height_ - 2, static_cast<int>((initial_pose.y + 5.0 - map_origin_y_) / map_resolution_));

    // 周囲3x3セルの距離重み（尤度場：壁に近づくほど滑らかにスコアが上がる）
    const double kernel[3][3] = {
        {0.35, 0.60, 0.35},
        {0.60, 1.00, 0.60},
        {0.35, 0.60, 0.35}
    };

    // 局所尤度場（必要な範囲だけ計算）
    std::vector<double> likelihood_field(map_width_ * map_height_, 0.0);
    for (int gy = min_gy; gy <= max_gy; ++gy) {
        for (int gx = min_gx; gx <= max_gx; ++gx) {
            double max_val = 0.0;
            for (int ky = -1; ky <= 1; ++ky) {
                for (int kx = -1; kx <= 1; ++kx) {
                    double l = log_odds_map_[(gy + ky) * map_width_ + (gx + kx)];
                    if (l > 0.0) {
                        max_val = std::max(max_val, l * kernel[ky + 1][kx + 1]);
                    }
                }
            }
            likelihood_field[gy * map_width_ + gx] = max_val;
        }
    }

    // 2. 双線形補間（Bilinear Interpolation）付き評価関数
    auto evaluatePose = [&](const Pose2D & cand, double dx_diff, double dy_diff, double dyaw_diff) -> double {
        double cos_y = std::cos(cand.yaw);
        double sin_y = std::sin(cand.yaw);

        double score = -15.0 * (dx_diff * dx_diff + dy_diff * dy_diff) - 8.0 * (dyaw_diff * dyaw_diff);

        for (const auto & pt : local_points) {
            double wx = cand.x + (pt.first * cos_y - pt.second * sin_y);
            double wy = cand.y + (pt.first * sin_y + pt.second * cos_y);

            // 連続グリッド座標（セル中心を基準に0.5オフセット）
            double fx = (wx - map_origin_x_) / map_resolution_ - 0.5;
            double fy = (wy - map_origin_y_) / map_resolution_ - 0.5;

            int gx0 = static_cast<int>(std::floor(fx));
            int gy0 = static_cast<int>(std::floor(fy));

            if (gx0 >= min_gx && gx0 < max_gx && gy0 >= min_gy && gy0 < max_gy) {
                double tx = fx - gx0;
                double ty = fy - gy0;

                double v00 = likelihood_field[gy0 * map_width_ + gx0];
                double v10 = likelihood_field[gy0 * map_width_ + (gx0 + 1)];
                double v01 = likelihood_field[(gy0 + 1) * map_width_ + gx0];
                double v11 = likelihood_field[(gy0 + 1) * map_width_ + (gx0 + 1)];

                // 4近傍の双線形補間値
                double interp = (1.0 - tx) * (1.0 - ty) * v00
                              + tx * (1.0 - ty) * v10
                              + (1.0 - tx) * ty * v01
                              + tx * ty * v11;
                score += interp;
            }
        }
        return score;
    };

    // 1段階目：粗探索（広い範囲で大きなズレを大まかに捉える）
    Pose2D best_pose = initial_pose;
    double best_score = evaluatePose(initial_pose, 0.0, 0.0, 0.0);

    for (double dyaw_c = -yaw_range; dyaw_c <= yaw_range + 1e-6; dyaw_c += yaw_step) {
        for (double dx_c = -xy_range; dx_c <= xy_range + 1e-6; dx_c += xy_step) {
            for (double dy_c = -xy_range; dy_c <= xy_range + 1e-6; dy_c += xy_step) {
                Pose2D cand{initial_pose.x + dx_c, initial_pose.y + dy_c, initial_pose.yaw + dyaw_c};
                double s = evaluatePose(cand, dx_c, dy_c, dyaw_c);
                if (s > best_score) {
                    best_score = s;
                    best_pose = cand;
                }
            }
        }
    }

    // 2段階目：精探索（1段階目の最良解の周辺を細かい刻みで追い込む）
    Pose2D coarse_best = best_pose;
    const double fine_xy_range = xy_step;
    const double fine_xy_step  = xy_step * 0.25;
    const double fine_yaw_range = yaw_step;
    const double fine_yaw_step  = yaw_step * 0.25;

    for (double dyaw_c = -fine_yaw_range; dyaw_c <= fine_yaw_range + 1e-6; dyaw_c += fine_yaw_step) {
        for (double dx_c = -fine_xy_range; dx_c <= fine_xy_range + 1e-6; dx_c += fine_xy_step) {
            for (double dy_c = -fine_xy_range; dy_c <= fine_xy_range + 1e-6; dy_c += fine_xy_step) {
                Pose2D cand{coarse_best.x + dx_c, coarse_best.y + dy_c, coarse_best.yaw + dyaw_c};
                double total_dx = cand.x - initial_pose.x;
                double total_dy = cand.y - initial_pose.y;
                double total_dyaw = cand.yaw - initial_pose.yaw;
                double s = evaluatePose(cand, total_dx, total_dy, total_dyaw);
                if (s > best_score) {
                    best_score = s;
                    best_pose = cand;
                }
            }
        }
    }

    return best_pose;
}


void AuSlamNode::updateMap(
    const Pose2D & robot_pose,
    const sensor_msgs::msg::LaserScan::SharedPtr & scan
) {
    Pose2D sensor_pose = robot_pose;
    try
    {
        geometry_msgs::msg::TransformStamped tf_base_to_scan = tf_buffer_->lookupTransform(
            base_frame_, scan->header.frame_id, tf2::TimePointZero);

        double dx = tf_base_to_scan.transform.translation.x;
        double dy = tf_base_to_scan.transform.translation.y;
        double dyaw = tf2::getYaw(tf_base_to_scan.transform.rotation);

        double cos_r = std::cos(robot_pose.yaw);
        double sin_r = std::sin(robot_pose.yaw);

        sensor_pose.x = robot_pose.x + (dx * cos_r - dy * sin_r);
        sensor_pose.y = robot_pose.y + (dx * sin_r + dy * cos_r);
        sensor_pose.yaw = std::atan2(
            std::sin(robot_pose.yaw + dyaw),
            std::cos(robot_pose.yaw + dyaw));
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Could not transform %s to %s: %s",
            base_frame_.c_str(), scan->header.frame_id.c_str(), ex.what());
        return;
    }
    
    auto [rx_grid, ry_grid] = worldToGrid(sensor_pose.x, sensor_pose.y);
    if (rx_grid == -1 || ry_grid == -1) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Robot out of map bounds! pose=(%.2f, %.2f), origin=(%.2f, %.2f), size=(%dx%d), res=%.3f",
            robot_pose.x, robot_pose.y, map_origin_x_, map_origin_y_, map_width_, map_height_, map_resolution_);
        return;
    }

    double angle = scan->angle_min;
    for (size_t i = 0; i < scan->ranges.size(); ++i, angle += scan->angle_increment) {
        float range = scan->ranges[i];

        // 無効値（inf, nan, 範囲外）をスキップ
        if (!std::isfinite(range) || range < scan->range_min || range > scan->range_max) {
            continue;
        }

        bool is_hit = true;
        double effective_range = range;

        if (!std::isfinite(range) || range >= scan->range_max) {
            is_hit = false;
            effective_range = scan->range_max * 0.98;
        }

        // ヒット点のワールド座標（map座標系）
        double world_angle = sensor_pose.yaw + angle;
        double wx = sensor_pose.x + effective_range * std::cos(world_angle);
        double wy = sensor_pose.y + effective_range * std::sin(world_angle);

        auto [hx_grid, hy_grid] = worldToGrid(wx, wy);
        if (hx_grid == -1 || hy_grid == -1) {
            continue;
        }

        // ロボット位置からヒット点の1セル手前までを「空き領域（Free）」として更新
        raytrace(rx_grid, ry_grid, hx_grid, hy_grid);
        
        // 壁にぶつかったヒット点セルを「占有領域（Occupied）」として更新
        if (is_hit) {
            int idx = hy_grid * map_width_ + hx_grid;
            log_odds_map_[idx] = std::min(log_odds_max_, log_odds_map_[idx] + log_odds_occ_);
        }
    }
}

void AuSlamNode::raytrace(int x0, int y0, int x1, int y1) 
{
    // プレゼンハム（Bresenham）の直線アルゴリズムで通過セルをFree更新
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    int x = x0;
    int y = y0;

    while (x != x1 || y != y1) {
        if (x >= 0 && x < map_width_ && y >= 0 && y < map_height_) {
            int idx = y * map_width_ + x;
            double current_l = log_odds_map_[idx];

            double free_delta = (current_l > 1.5) ? (log_odds_free_ * 0.25) : log_odds_free_;
            log_odds_map_[idx] = std::max(log_odds_min_, current_l + free_delta);
        }
        
        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x += sx;
        }
        if (e2 < dx) {
            err += dx;
            y += sy;
        }
    }
}

std::pair<int, int> AuSlamNode::worldToGrid(double wx, double wy) 
{
    int gx = static_cast<int>(std::floor((wx - map_origin_x_) / map_resolution_));
    int gy = static_cast<int>(std::floor((wy - map_origin_y_) / map_resolution_));
    if (gx < 0 || gx >= map_width_ || gy < 0 || gy >= map_height_) {
        return {-1, -1};
    }
    return {gx, gy};
}

void AuSlamNode::mapTimerCallback()
{
    publishMap();
}

void AuSlamNode::publishMap()
{
    nav_msgs::msg::OccupancyGrid grid_msg;
    grid_msg.header.stamp = this->now();
    grid_msg.header.frame_id = map_frame_;

    grid_msg.info.resolution = map_resolution_;
    grid_msg.info.width = map_width_;
    grid_msg.info.height = map_height_;
    grid_msg.info.origin.position.x = map_origin_x_;
    grid_msg.info.origin.position.y = map_origin_y_;
    grid_msg.info.origin.position.z = 0.0;
    grid_msg.info.origin.orientation.w = 1.0;

    grid_msg.data.resize(map_width_ * map_height_);

    for (size_t i = 0; i <log_odds_map_.size(); ++i) {
        double l = log_odds_map_[i];
        if (std::abs(l) < 1e-3) {
            grid_msg.data[i] = -1;
        } else {
            // 対数オッズ -> 占有確立 [0.0, 1.0] -> OccupancyGrid [0, 100]
            double prob = 1.0 - (1.0 / (1.0 + std::exp(l)));
            grid_msg.data[i] = static_cast<int8_t>(std::round(prob * 100.0));
        }
    }

    map_pub_->publish(grid_msg);
}

void AuSlamNode::publishTransform(const rclcpp::Time & stamp)
{
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = map_frame_;
    tf_msg.child_frame_id = odom_frame_;

    tf_msg.transform.translation.x = map_to_odom_.x;
    tf_msg.transform.translation.y = map_to_odom_.y;
    tf_msg.transform.translation.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, map_to_odom_.yaw);
    tf_msg.transform.rotation = tf2::toMsg(q);

    tf_broadcaster_->sendTransform(tf_msg);
}

}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<winter_navigation_test::AuSlamNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}