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

#include "au_amcl/au_amcl_node.hpp"

#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

namespace winter_navigation_test {

AuAmclNode::AuAmclNode(const rclcpp::NodeOptions & options)
    : Node("au_amcl_node", options), rng_(std::random_device{}())
{
    // 1. パラメーターの再設定
    declareParameters();

    // 2. TF2 バッファ・リスナー・ブロードキャスタの初期化
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    // 3. Subscriberの作成
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, std::bind(&AuAmclNode::odomCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10, std::bind(&AuAmclNode::scanCallback, this, std::placeholders::_1));

    initial_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10, std::bind(&AuAmclNode::initialposeCallback, this, std::placeholders::_1));

    rclcpp::QoS map_qos(rclcpp::KeepLast(1));
    map_qos.transient_local();
    map_qos.reliable();
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos, std::bind(&AuAmclNode::mapCallback, this, std::placeholders::_1));

    // 4. Publisherの作成
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", 10);

    particle_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/particle_cloud", 10);
        
    // 初期パーティクル生成
    initParticles(init_x_, init_y_, init_yaw_, init_std_x_, init_std_y_, init_std_yaw_);

    RCLCPP_INFO(this->get_logger(), "AuAmcl Node initialized with %d particles.", num_particles_);
}

void AuAmclNode::declareParameters()
{
    num_particles_ = this->declare_parameter<int>("num_particles", num_particles_);
    
    init_x_ = this->declare_parameter<double>("init_x", init_x_);
    init_y_ = this->declare_parameter<double>("init_y", init_y_);
    init_yaw_ = this->declare_parameter<double>("init_yaw", init_yaw_);
    init_std_x_ = this->declare_parameter<double>("init_std_x", init_std_x_);
    init_std_y_ = this->declare_parameter<double>("init_std_y", init_std_y_);
    init_std_yaw_ = this->declare_parameter<double>("init_std_yaw", init_std_yaw_);

    map_frame_ = this->declare_parameter<std::string>("map_frame", map_frame_);
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", odom_frame_);
    base_frame_ = this->declare_parameter<std::string>("base_frame", base_frame_);

    alpha1_ = this->declare_parameter<double>("alpha1", alpha1_);
    alpha2_ = this->declare_parameter<double>("alpha2", alpha2_);
    alpha3_ = this->declare_parameter<double>("alpha3", alpha3_);
    alpha4_ = this->declare_parameter<double>("alpha4", alpha4_);

    min_update_dist_  = this->declare_parameter<double>("min_update_dist", min_update_dist_);
    min_update_angle_ = this->declare_parameter<double>("min_update_angle", min_update_angle_);
    z_hit_            = this->declare_parameter<double>("z_hit", z_hit_);
    z_rand_           = this->declare_parameter<double>("z_rand", z_rand_);
    sigma_hit_        = this->declare_parameter<double>("sigma_hit", sigma_hit_);
    max_occ_dist_     = this->declare_parameter<double>("max_occ_dist", max_occ_dist_);
    laser_beam_step_  = this->declare_parameter<int>("laser_beam_step", laser_beam_step_);

    is_holonomic_     = this->declare_parameter<bool>("is_holonomic", is_holonomic_);
}

void AuAmclNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    map_ = *msg;
    has_map_ = true;
    computeLikelihoodField();
    RCLCPP_INFO(this->get_logger(), "Map received: %ux%u (res: %.3fm)",
        map_.info.width, map_.info.height, map_.info.resolution);
}

void AuAmclNode::initialposeCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double yaw = tf2::getYaw(msg->pose.pose.orientation);

    // 共分散行列の体格成分から標準偏差を取得 (0の場合はデフォルト値を使用)
    double std_x = (msg->pose.covariance[0] > 1e-4) ? std::sqrt(msg->pose.covariance[0]) : init_std_x_;
    double std_y = (msg->pose.covariance[7] > 1e-4) ? std::sqrt(msg->pose.covariance[7]) : init_std_y_;
    double std_yaw = (msg->pose.covariance[35] > 1e-4) ? std::sqrt(msg->pose.covariance[35]) : init_std_yaw_;

    initParticles(x, y, yaw, std_x, std_y, std_yaw);
    has_last_scan_odom_ = false;
    updateEstimateAndTf();
    publishParticles(this->now());

    RCLCPP_INFO(this->get_logger(), "Initial pose set to (%.2f, %.2f, %.2f)", x, y, yaw);
}

void AuAmclNode::initParticles(double x, double y, double yaw, double std_x, double std_y, double std_yaw)
{
    std::normal_distribution<double> dist_x(x, std_x);
    std::normal_distribution<double> dist_y(y, std_y);
    std::normal_distribution<double> dist_yaw(yaw, std_yaw);

    particles_.resize(num_particles_);
    double uniform_weight = 1.0 / static_cast<double>(num_particles_);

    for (auto & p : particles_) {
        p.pose.x = dist_x(rng_);
        p.pose.y = dist_y(rng_);
        double raw_yaw = dist_yaw(rng_);
        p.pose.yaw = std::atan2(std::sin(raw_yaw), std::cos(raw_yaw));
        p.weight = uniform_weight;
    }

    estimated_pose_ = {x, y, yaw};
}

void AuAmclNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    odom_pose_.x = msg->pose.pose.position.x;
    odom_pose_.y = msg->pose.pose.position.y;
    odom_pose_.yaw = tf2::getYaw(msg->pose.pose.orientation);

    if (!has_odom_) {
        last_odom_pose_ = odom_pose_;
        has_odom_ = true;
    }
    
    motionUpdate(last_odom_pose_, odom_pose_);
    last_odom_pose_ = odom_pose_;

    updateEstimateAndTf();
    publishTransform(msg->header.stamp);
    publishParticles(msg->header.stamp);
    publishPose(msg->header.stamp);
}

void AuAmclNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    if (!has_map_ || !has_odom_) {
        return;
    }

    if (has_last_scan_odom_) {
        double dx = odom_pose_.x - last_scan_odom_.x;
        double dy = odom_pose_.y - last_scan_odom_.y;
        double dist = std::hypot(dx, dy);
        double dyaw = std::abs(normalizeAngle(odom_pose_.yaw - last_scan_odom_.yaw));
        if (dist < min_update_dist_ && dyaw < min_update_angle_) {
            return;
        }
    }

    measurementUpdate(msg);
    resampleParticles();

    last_scan_odom_ = odom_pose_;
    has_last_scan_odom_ = true;

    updateEstimateAndTf();
    publishTransform(msg->header.stamp);
    publishParticles(msg->header.stamp);
    publishPose(msg->header.stamp);
}

void AuAmclNode::updateEstimateAndTf()
{
    // パーティクルの重み月平均（角度は円周平均）から推定姿勢を算出
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_cos = 0.0;
    double sum_sin = 0.0;
    double total_weight = 0.0;

    for (const auto & p : particles_) {
        sum_x += p.pose.x * p.weight;
        sum_y += p.pose.y * p.weight;
        sum_cos += std::cos(p.pose.yaw) * p.weight;
        sum_sin += std::sin(p.pose.yaw) * p.weight;
        total_weight += p.weight;
    }

    if (total_weight > 0.0) {
        estimated_pose_.x = sum_x / total_weight;
        estimated_pose_.y = sum_y / total_weight;
        estimated_pose_.yaw = std::atan2(sum_sin, sum_cos);
    }

    if (!has_odom_) {
        return;
    }

    // estimated_pose_ = map_to_odom_ * odom_pose_ より map_to_odom_ を逆算
    double new_map_yaw = std::atan2(
        std::sin(estimated_pose_.yaw - odom_pose_.yaw),
        std::cos(estimated_pose_.yaw - odom_pose_.yaw));
    double cos_nm = std::cos(new_map_yaw);
    double sin_nm = std::sin(new_map_yaw);

    map_to_odom_.x = estimated_pose_.x - (odom_pose_.x * cos_nm - odom_pose_.y * sin_nm);
    map_to_odom_.y = estimated_pose_.y - (odom_pose_.x * sin_nm + odom_pose_.y * cos_nm);
    map_to_odom_.yaw = new_map_yaw;
}

void AuAmclNode::publishParticles(const rclcpp::Time & stamp)
{
    visualization_msgs::msg::MarkerArray msg;
    msg.markers.resize(particles_.size());

    double max_weight = 0.0;
    for (const auto & p : particles_) {
        if (p.weight > max_weight) {
            max_weight = p.weight;
        }
    }

    for (size_t i = 0; i < particles_.size(); ++i) {
        auto & marker = msg.markers[i];
        marker.header.stamp = stamp;
        marker.header.frame_id = map_frame_;
        marker.ns = "particles";
        marker.id = static_cast<int>(i);
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // 位置と姿勢
        marker.pose.position.x = particles_[i].pose.x;
        marker.pose.position.y = particles_[i].pose.y;
        marker.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, particles_[i].pose.yaw);
        marker.pose.orientation = tf2::toMsg(q);

        double ratio = (max_weight > 0.0) ? (particles_[i].weight / max_weight) : 1.0;

        marker.scale.x = 0.08 + 0.12 * ratio;
        marker.scale.y = 0.02;
        marker.scale.z = 0.02;

        marker.color.r = static_cast<float>(ratio);
        marker.color.g = 0.1f;
        marker.color.b = static_cast<float>(1.0 - ratio);
        marker.color.a = 0.8f;
    }

    particle_pub_->publish(msg);
}

void AuAmclNode::publishPose(const rclcpp::Time & stamp)
{
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = map_frame_;
    msg.pose.pose.position.x = estimated_pose_.x;
    msg.pose.pose.position.y = estimated_pose_.y;
    msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, estimated_pose_.yaw);
    msg.pose.pose.orientation = tf2::toMsg(q);

    pose_pub_->publish(msg);
}

void AuAmclNode::publishTransform(const rclcpp::Time & stamp)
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

double AuAmclNode::normalizeAngle(double angle) 
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

void AuAmclNode::motionUpdate(const Pose2D & prev_odom, const Pose2D & curr_odom)
{
    double dx = curr_odom.x - prev_odom.x;
    double dy = curr_odom.y - prev_odom.y;
    double dyaw = normalizeAngle(curr_odom.yaw - prev_odom.yaw);
    double trans = std::hypot(dx, dy);

    if (trans < 1e-4 && std::abs(dyaw) < 1e-4) {
        return;
    }

    if (is_holonomic_) {
        // 全方向移動ロボット
        double cos_p = std::cos(prev_odom.yaw);
        double sin_p = std::sin(prev_odom.yaw);
        double local_dx = dx * cos_p + dy * sin_p;
        double local_dy = -dx * sin_p + dy * cos_p;

        double std_dx   = std::max(alpha1_ * std::abs(local_dx) + alpha2_ * std::abs(local_dy), 0.01);
        double std_dy   = std::max(alpha1_ * std::abs(local_dy) + alpha2_ * std::abs(local_dx), 0.01);
        double std_dyaw = std::max(alpha3_ * std::abs(dyaw)     + alpha4_ * trans, 0.01);

        std::normal_distribution<double> dist_dx(0.0, std::max(std_dx, 1e-6));
        std::normal_distribution<double> dist_dy(0.0, std::max(std_dy, 1e-6));
        std::normal_distribution<double> dist_dyaw(0.0, std::max(std_dyaw, 1e-6));
        
        for (auto & p : particles_) {
            double hat_dx   = local_dx + dist_dx(rng_);
            double hat_dy   = local_dy + dist_dy(rng_);
            double hat_dyaw = dyaw     + dist_dyaw(rng_);

            double cos_y = std::cos(p.pose.yaw);
            double sin_y = std::sin(p.pose.yaw);

            p.pose.x += hat_dx * cos_y - hat_dy * sin_y;
            p.pose.y += hat_dx * sin_y + hat_dy * cos_y;
            p.pose.yaw = normalizeAngle(p.pose.yaw + hat_dyaw);
        }
    } else {
        // 差動2輪

        // 1. 移動を「第1回転 -> 並進 -> 第2回転」に分解
        // その場旋回（transが極小）のときは rot1 を 0 にして角度の不安定さを防ぐ
        double rot1 = (trans < 1e-3) ? 0.0 : normalizeAngle(std::atan2(dy, dx) - prev_odom.yaw);
        double rot2 = normalizeAngle(dyaw - rot1);
        
        // 交代走行に対応 (もしロボットの向きと移動方向が90度逆以上なら後退とみなす)
        if (std::abs(rot1) > M_PI_2) {
            rot1 = normalizeAngle(rot1 + M_PI);
            rot2 = normalizeAngle(dyaw - rot1);
            trans = -trans;
        }

        // 2. 各動作量に比例した標準偏差を算出
        double std_rot1  = std::max(alpha1_ * std::abs(rot1) + alpha2_ * std::abs(trans), 0.01);
        double std_trans = std::max(alpha3_ * std::abs(trans) + alpha4_ * (std::abs(rot1) + std::abs(rot2)), 0.01);
        double std_rot2  = std::max(alpha1_ * std::abs(rot2) + alpha2_ * std::abs(trans), 0.01);

        std::normal_distribution<double> dist_rot1(0.0, std::max(std_rot1, 1e-6));
        std::normal_distribution<double> dist_trans(0.0, std::max(std_trans, 1e-6));
        std::normal_distribution<double> dist_rot2(0.0, std::max(std_rot2, 1e-6));

        // 3. 全パーティクルにノイズ付き移動量を適用
        for (auto & p : particles_) {
            double hat_rot1  = rot1  + dist_rot1(rng_);
            double hat_trans = trans + dist_trans(rng_);
            double hat_rot2  = rot2  + dist_rot2(rng_);

            p.pose.x += hat_trans * std::cos(p.pose.yaw + hat_rot1);
            p.pose.y += hat_trans * std::sin(p.pose.yaw + hat_rot1);
            p.pose.yaw = normalizeAngle(p.pose.yaw + hat_rot1 + hat_rot2);
        }
    }
}

void AuAmclNode::computeLikelihoodField()
{
    int width = static_cast<int>(map_.info.width);
    int height = static_cast<int>(map_.info.height);
    double res = map_.info.resolution;

    // 1. 全セルの「最も近い壁までの距離 (セル単位) 」をマルチソースBFSで高速計算
    std::vector<double> dist_grid(width * height, max_occ_dist_ + res);
    std::queue<std::pair<int, int>> q;

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int idx = y * width + x;
            // 占有セル (壁: 50以上) を距離 0 の始点としてキューに入れる
            if (map_.data[idx] >= 50) {
                dist_grid[idx] = 0.0;
                q.emplace(x, y);
            }
        }
    }

    const int dx8[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    const int dy8[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    const double step_cost[8] = {
        std::sqrt(2.0) * res, res, std::sqrt(2.0) * res,
        res,                       res,
        std::sqrt(2.0) * res, res, std::sqrt(2.0) * res
    };

    while (!q.empty()) {
        auto [cx, cy] = q.front();
        q.pop();
        double cd = dist_grid[cy * width + cx];

        for (int i = 0; i < 8; ++i) {
            int nx = cx + dx8[i];
            int ny = cy + dy8[i];
            if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                double nd = cd + step_cost[i];
                int nidx = ny * width + nx;
                if (nd < dist_grid[nidx] && nd <= max_occ_dist_) {
                    dist_grid[nidx] = nd;
                    q.emplace(nx, ny);
                }
            }
        }
    }

    // 2. 距離をガウス尤度に変換してテーブル保存
    likelihood_field_.resize(width * height);
    double denom = 2.0 * sigma_hit_ * sigma_hit_;
    double rand_prob = z_rand_ / 3.5;

    for (int i = 0; i < width * height; ++i) {
        double d = dist_grid[i];
        double p_hit = (d <= max_occ_dist_) ? std::exp(-(d * d) /denom) : 0.0;
        likelihood_field_[i] = z_hit_ * p_hit + rand_prob;
    }

    has_likelihood_field_ = true;
}

void AuAmclNode::measurementUpdate(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
    double lx_offset = 0.0, ly_offset = 0.0, lyaw_offset = 0.0;
    try {
        geometry_msgs::msg::TransformStamped tf_base_to_scan = tf_buffer_->lookupTransform(
            base_frame_, scan->header.frame_id, tf2::TimePointZero);
        lx_offset = tf_base_to_scan.transform.translation.x;
        ly_offset = tf_base_to_scan.transform.translation.y;
        lyaw_offset = tf2::getYaw(tf_base_to_scan.transform.rotation);
    } catch (const tf2::TransformException &) {
        return;
    }

    // ロボット座標系での有効なヒット点群を事前抽出
    std::vector<std::pair<double, double>> local_points;
    int step = std::max(1, laser_beam_step_);
    double angle = scan->angle_min;
    for (size_t i = 0; i < scan->ranges.size(); i += step, angle += scan->angle_increment * step) {
        float r = scan->ranges[i];
        if (!std::isfinite(r) || r < scan->range_min || r >= scan->range_max) {
            continue;
        }
        double px = lx_offset + r * std::cos(lyaw_offset + angle);
        double py = ly_offset + r * std::sin(lyaw_offset + angle);
        local_points.emplace_back(px, py);
    }

    if (local_points.empty()) {
        return;
    }

    int width = static_cast<int>(map_.info.width);
    int height = static_cast<int>(map_.info.height);
    double res = map_.info.resolution;
    double origin_x = map_.info.origin.position.x;
    double origin_y = map_.info.origin.position.y;
    double out_of_map_prob = z_rand_ / 3.5;

    // 対数尤度で各パーティクルを評価（アンダーフロー防止）
    std::vector<double> log_weights(particles_.size(), 0.0);
    double max_log_weight = -1e18;

    for (size_t i = 0; i< particles_.size(); ++i) {
        const auto & pose = particles_[i].pose;
        double cos_y = std::cos(pose.yaw);
        double sin_y = std::sin(pose.yaw);

        // 以前の重みを引き継ぐ(対数加算)
        double log_w = std::log(std::max(particles_[i].weight, 1e-12));
        double beam_weight = 1.0 / std::sqrt(static_cast<double>(local_points.size()));

        for (const auto & pt : local_points) {
            double wx = pose.x + (pt.first * cos_y - pt.second * sin_y);
            double wy = pose.y + (pt.first * sin_y + pt.second * cos_y);

            int gx = static_cast<int>(std::floor((wx - origin_x) / res));
            int gy = static_cast<int>(std::floor((wy - origin_y) / res));

            double prob = out_of_map_prob;
            if (gx >= 0 && gx < width && gy >= 0 && gy < height) {
                prob = likelihood_field_[gy * width + gx];
            }
            log_w += beam_weight * std::log(std::max(prob, 1e-12));
        }

        log_weights[i] = log_w;
        if (log_w > max_log_weight) {
            max_log_weight = log_w;
        }
    }

    // Log-Sub-Exp トリックで通常の確立重みに戻して正規化
    double weight_sum = 0.0;
    for (size_t i = 0; i < particles_.size(); ++i) {
        particles_[i].weight = std::exp(log_weights[i] - max_log_weight);
        weight_sum += particles_[i].weight;
    }

    if (weight_sum > 0.0) {
        for (auto & p : particles_) {
            p.weight /= weight_sum;
        }
    } else {
        double uniform = 1.0 / static_cast<double>(particles_.size());
        for (auto & p : particles_) {
            p.weight = uniform;
        }
    }
}

void AuAmclNode::resampleParticles()
{
    size_t n = particles_.size();
    if (n == 0) {
        return;
    }

    // 有効サンプル数N_eff = 1 / sum(w_i^2)を計算
    double sq_sum = 0.0;
    for (const auto & p :particles_) {
        sq_sum += p.weight * p.weight;
    }
    double n_eff = (sq_sum > 0.0) ? (1.0 / sq_sum) : 0.0;

    // まだパーティクルの多様性が十分残っている場合はリサンプリングをスキップ
    if (n_eff >= static_cast<double>(n) * 0.5) {
        return;
    }

    // 系統リサンプリング（Systematic Resampling / 低分散リサンプリング）
    std::vector<Particle> new_particles;
    new_particles.reserve(n);

    std::uniform_real_distribution<double> dist(0.0, 1.0 / static_cast<double>(n));
    double r = dist(rng_);
    double c = particles_[0].weight;
    size_t idx = 0;
    double uniform_weight = 1.0 / static_cast<double>(n);

    for (size_t m = 0; m < n; ++m) {
        double u = r + static_cast<double>(m) * uniform_weight;
        while (u > c && idx < n - 1) {
            ++idx;
            c += particles_[idx].weight;
        }
        Particle chosen = particles_[idx];
        chosen.weight = uniform_weight;
        new_particles.push_back(chosen);
    }

    particles_ = std::move(new_particles);
}

}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<winter_navigation_test::AuAmclNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}