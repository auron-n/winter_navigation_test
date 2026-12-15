/**
 * @file path_planner_node.hpp
 * @brief A*などを使った経路作成
 * 
 * A*などを使った経路作成
 * 入力: /amcl_pose (geometry_msgs::msg::PoseWithCovarianceStamped), /costmap（nav_msgs::msg::OccupancyGrid), /goal_pose(geometry_msgs::msg::PoseStamped)
 * 出力: /plan (nav_msgs::msg::Path)
 */

#include "au_navigation/path_planner_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <queue>

using namespace std::chrono_literals;

namespace winter_navigation_test {

namespace au_navigation {
    
double heuristic(int x, int y, int goal_x, int goal_y)
{
    const double dx = std::abs(x - goal_x);

    const double dy = std::abs(y - goal_y);

    const double diagonal = std::min(dx, dy);

    const double straight = std::max(dx, dy) - diagonal;

    return diagonal * std::sqrt(2.0) + straight;
}

struct CompareAStarNode {
    bool operator()(const AStarNode& a, const AStarNode& b) const
    {
        return a.f > b.f;
    }
};

PathPlannerNode::PathPlannerNode(const rclcpp::NodeOptions & options) 
    : Node("path_planner_node", options)
{
    declareParameters();

    rclcpp::QoS map_qos(rclcpp::KeepLast(1));

    map_qos.reliable();
    map_qos.transient_local();

    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        costmap_topic_,
        map_qos,
        std::bind(&PathPlannerNode::mapCallback, this, std::placeholders::_1)
    );

    goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_topic_, 10, std::bind(&PathPlannerNode::goalPoseCallback, this, std::placeholders::_1)
    );

    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(path_topic_, 10);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() {getRobotPose();});

    RCLCPP_INFO(this->get_logger(), "Path planner started");
}

void PathPlannerNode::declareParameters() 
{
    map_frame_     = this->declare_parameter("map_frame", map_frame_);
    base_frame_    = this->declare_parameter("base_frame", base_frame_);
    costmap_topic_ = this->declare_parameter("costmap_topic", costmap_topic_);
    goal_topic_    = this->declare_parameter("goal_topic", goal_topic_);
    path_topic_    = this->declare_parameter("path_topic", path_topic_);

    cost_factor_ = this->declare_parameter("cost_factor", cost_factor_);

    start_snap_radius_ = this->declare_parameter("start_snap_radius", start_snap_radius_);
    goal_snap_radius_  = this->declare_parameter("goal_snap_radius", goal_snap_radius_);
}

void PathPlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr grid_msg)
{
    const unsigned int new_width = grid_msg->info.width;
    const unsigned int new_height = grid_msg->info.height;

    if (grid_msg->data.size() < static_cast<std::size_t>(new_width) * new_height) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Costmap data is too small: data=%zu, expected=%zu",
            grid_msg->data.size(),
            static_cast<std::size_t>(new_width) * new_height
        );

        return;
    }

    if (grid_msg->info.resolution <= 0.0f) {
        RCLCPP_ERROR(this->get_logger(), "Costmap resolution is invalid.");

        return;
    }

    if (grid_msg->header.frame_id != map_frame_) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Costmap frame is not %s: %s",
            map_frame_.c_str(),
            grid_msg->header.frame_id.c_str()
        );

        return;
    }

    width_ = new_width;
    height_ = new_height;

    resolution_ = grid_msg->info.resolution;

    origin_x_ = grid_msg->info.origin.position.x;
    origin_y_ = grid_msg->info.origin.position.y;

    planning_grid_.assign(static_cast<std::size_t>(width_) * height_, 0);

    for (unsigned int y = 0; y < height_; ++y) {
        for (unsigned int x = 0; x < width_; ++x) {
            const std::size_t index = static_cast<std::size_t>(y) * width_ + x;

            planning_grid_[index] = static_cast<uint8_t>(grid_msg->data[index]);
        }
    }

    RCLCPP_INFO(
        this->get_logger(),
        "Costmap received: width=%u, height=%u, resolution=%.3f",
        width_,
        height_,
        resolution_
    );

    std::map<int, int> value_count;

    for (const uint8_t value : planning_grid_) {
        value_count[value]++;
    }

    for (const auto& [value, count] : value_count) {
        RCLCPP_INFO(this->get_logger(), "Cost %d: %d cells", value, count);
    }
}

void PathPlannerNode::goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) 
{
    if (planning_grid_.empty()) {
        RCLCPP_WARN(this->get_logger(), "Costmap has not been received yet.");

        return;
    }

    if (msg->header.frame_id != map_frame_) {
        RCLCPP_WARN(this->get_logger(), "Goal frame is not map: %s", msg->header.frame_id.c_str());

        return;
    }

    // ゴール受信時に最新のロボット位置を取得する
    if (!getRobotPose()) {
        RCLCPP_WARN(this->get_logger(), "Robot pose is unavailable. Planning aborted.");

        return;
    }

    goal_x_ = msg->pose.position.x;
    goal_y_ = msg->pose.position.y;

    RCLCPP_INFO(this->get_logger(), "Goal received: x=%.3f, y=%.3f", goal_x_, goal_y_);

    auto [goal_grid_x, goal_grid_y] = worldToGrid(goal_x_, goal_y_);

    int grid_x = goal_grid_x;
    int grid_y = goal_grid_y;

    if (!isInsideGrid(grid_x, grid_y)){
        RCLCPP_WARN(this->get_logger(), "Goal is outside the costmap: x=%d, y=%d", grid_x, grid_y);

        return;
    }

    RCLCPP_INFO(this->get_logger(), "Goal grid position: x=%d, y=%d", grid_x, grid_y);

    /*
     * ゴールが通行不可セル(膨張領域内など)なら、最寄りの通行可能セルへスナップする。
     */
    bool goal_snapped = false;

    if (!isPassable(grid_x, grid_y)) {
        const int radius_cells = static_cast<int>(std::ceil(goal_snap_radius_ / resolution_));

        const auto snapped = findNearestPassable(grid_x, grid_y, radius_cells);

        if (!snapped) {
            RCLCPP_WARN(this->get_logger(), "Goal is not passable and no free cell is nearby.");

            return;
        }

        grid_x = snapped->first;
        grid_y = snapped->second;
        goal_snapped = true;

        RCLCPP_WARN(
            this->get_logger(), "Goal cell is occupied. Snapped to x=%d, y=%d", grid_x, grid_y
        );
    }

    auto [robot_grid_x, robot_grid_y] = worldToGrid(robot_x_, robot_y_);

    int start_x = robot_grid_x;
    int start_y = robot_grid_y;

    /*
     * ロボットが膨張領域内にいる場合は、最寄りの通行可能セルからA*を開始する。
     */
    bool start_snapped = false;

    if (!isPassable(start_x, start_y)) {
        const int radius_cells = static_cast<int>(std::ceil(start_snap_radius_ / resolution_));

        const auto snapped = findNearestPassable(start_x, start_y, radius_cells);

        if (!snapped) {
            RCLCPP_WARN(
                this->get_logger(), "Robot is not on a passable cell and no free cell is nearby."
            );

            return;
        }

        start_x = snapped->first;
        start_y = snapped->second;
        start_snapped = true;

        RCLCPP_WARN(
            this->get_logger(),
            "Robot cell is occupied. Start snapped to x=%d, y=%d",
            start_x,
            start_y
        );
    }

    auto path = aStar(start_x, start_y, grid_x, grid_y);

    if (path.empty()) {
        RCLCPP_WARN(this->get_logger(), "No A* path available.");

        return;
    }

    // TODO: 滑らかにする処理

    nav_msgs::msg::Path path_msg;

    path_msg.header.stamp    = this->now();
    path_msg.header.frame_id = map_frame_;

    double previous_yaw = 0.0;

    // TODO: 滑らかにした後のパスにする
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto [wx, wy] = gridToWorld(path[i].first, path[i].second);

        geometry_msgs::msg::PoseStamped pose;
        pose.header = path_msg.header;
        pose.pose.position.x = wx;
        pose.pose.position.y = wy;
        pose.pose.position.z = 0.0;

        if (i + 1 == path.size()) {
            pose.pose.orientation = msg->pose.orientation;
        } else {
            const auto [next_wx, next_wy] = gridToWorld(path[i + 1].first, path[i + 1].second);
            const double dx = next_wx - wx;
            const double dy = next_wy - wy;

            if (std::hypot(dx, dy) > 1e-9) {
                previous_yaw = std::atan2(dy, dx);
            }

            pose.pose.orientation.x = 0.0;
            pose.pose.orientation.y = 0.0;
            pose.pose.orientation.z = std::sin(previous_yaw * 0.5);
            pose.pose.orientation.w = std::cos(previous_yaw * 0.5);
        }

        path_msg.poses.push_back(pose);
    }

    path_pub_->publish(path_msg);

    RCLCPP_INFO(this->get_logger(), "Published Path with %zu points.", path_msg.poses.size());
}

bool PathPlannerNode::getRobotPose() {
    try {
        auto transform = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
        robot_x_ = transform.transform.translation.x;
        robot_y_ = transform.transform.translation.y;

        has_pose_ = true;
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000, "Could not get transform: %s", ex.what()
        );

        has_pose_ = false;

        return false;
    }

    // コストマップ未受信(resolution_ = 0)のときに座標変換しないようにする
    if (planning_grid_.empty()) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000, "Costmap has not been received yet."
        );
        return false;
    }

    auto [grid_x, grid_y] = worldToGrid(robot_x_, robot_y_);

    if (!isInsideGrid(grid_x, grid_y)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            2000,
            "Robot is outside the costmap: x=%d, y=%d",
            grid_x,
            grid_y
        );

        return false;
    }

    // 膨張領域内にいても計画は可能 (スタート地点を最寄りの通行可能セルにスナップする) 
    if (!isPassable(grid_x, grid_y)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000, "Robot cell is occupied!"
        );
    }

    return true;
}

std::pair<int, int> PathPlannerNode::worldToGrid(double wx, double wy)
{
    return {
        static_cast<int>(std::floor((wx - origin_x_) / resolution_)),
        static_cast<int>(std::floor((wy - origin_y_) / resolution_))
    };
}

std::pair<double, double> PathPlannerNode::gridToWorld(int gx, int gy) {
    return {origin_x_ + (gx + 0.5) * resolution_, origin_y_ + (gy + 0.5) * resolution_};
}

bool PathPlannerNode::isInsideGrid(int x, int y)
{
    return x >= 0 && x < static_cast<int>(width_) && y >= 0 && y < static_cast<int>(height_);
}

bool PathPlannerNode::isPassable(int x, int y)
{
    if (!isInsideGrid(x, y)) {
        return false;
    }

    return planning_grid_[gridIndex(x, y)] < 100;
}

std::size_t PathPlannerNode::gridIndex(int x, int y) const
{
    return static_cast<std::size_t>(y) * width_ + static_cast<std::size_t>(x);
}

std::optional<std::pair<int, int>> PathPlannerNode::findNearestPassable(
    int x, int y, int max_radius_cells
) 
{
    // 半径内の全ての全セルを調べ、ユークリッド距離が最も近い通行可能セルを返す

    if (max_radius_cells <= 0) {
        return std::nullopt;
    }

    double best_distance = std::numeric_limits<double>::infinity();

    std::optional<std::pair<int, int>> best;

    for (int dy = -max_radius_cells; dy <= max_radius_cells; ++dy) {
        for (int dx = -max_radius_cells; dx <= max_radius_cells; ++dx) {
            const int nx = x + dx;
            const int ny = y + dy;

            if (!isPassable(nx, ny)) {
                continue;
            }

            const double distance = std::hypot(dx, dy);

            if (distance > max_radius_cells) {
                continue;
            }

            if (distance < best_distance) {
                best_distance = distance;
                best = std::make_pair(nx, ny);
            }
        }
    }

    return best;
}

std::vector<std::pair<int, int>> PathPlannerNode::aStar(
    int start_x, int start_y, int goal_x, int goal_y
)
{
    std::vector<std::pair<int, int>> path;

    if (!isInsideGrid(start_x, start_y) || !isInsideGrid(goal_x, goal_y)) {
        RCLCPP_WARN(this->get_logger(), "A*: Start or Goal is outside the grid.");

        return path;
    }

    if (!isPassable(start_x, start_y) || !isPassable(goal_x, goal_y)) {
        RCLCPP_WARN(this->get_logger(), "A*: Start or Goal is not passable.");

        return path;
    }

    std::priority_queue<AStarNode, std::vector<AStarNode>, CompareAStarNode> open_list;

    // 1次元配列（index = y * width_ + x）
    const std::size_t cell_count = static_cast<std::size_t>(width_) * height_;

    std::vector<double> g_cost(cell_count, std::numeric_limits<double>::infinity());

    std::vector<int> parent(cell_count, -1);

    const double start_h = heuristic(start_x, start_y, goal_x, goal_y);

    AStarNode start_node{start_x, start_y, 0.0, start_h, start_h};

    open_list.push(start_node);

    g_cost[gridIndex(start_x, start_y)] = 0.0;

    const int dx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

    const int dy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

    bool found = false;

    while ( (!open_list.empty())){
        AStarNode current = open_list.top();
        
        open_list.pop();

        if (current.g > g_cost[gridIndex(current.x, current.y)]) {
            continue;
        }

        if (current.x == goal_x && current.y == goal_y) {
            found = true;
            break;
        }

        for (int i = 0; i < 8; ++i) {
            const int next_x = current.x + dx[i];
            const int next_y = current.y + dy[i];

            if (!isInsideGrid(next_x, next_y) || !isPassable(next_x, next_y)) {
                continue;
            }

            if (dx[i] != 0 && dy[i] != 0) {
                if (!isPassable(current.x + dx[i], current.y) ||
                    !isPassable(current.x, current.y + dy[i])) {
                    continue;
                }
            }

            const double move_cost = (dx[i] != 0 && dy[i] != 0) ? std::sqrt(2.0) : 1.0;

            const double cost_penalty = 
                static_cast<double>(planning_grid_[gridIndex(next_x, next_y)]) * cost_factor_;

            const double new_g = current.g + move_cost + cost_penalty;

            if (new_g >= g_cost[gridIndex(next_x, next_y)]) {
                continue;
            }

            const double new_h = heuristic(next_x, next_y, goal_x, goal_y);

            const double new_f = new_g + new_h;

            AStarNode next_node{next_x, next_y, new_g, new_h, new_f};

            g_cost[gridIndex(next_x, next_y)] = new_g;

            parent[gridIndex(next_x, next_y)] = static_cast<int>(gridIndex(current.x, current.y));

            open_list.push(next_node);
        }
    }
    
    if (!found) {
        RCLCPP_WARN(this->get_logger(), "A*: Path not found.");

        return path;
    }

    const int start_index = static_cast<int>(gridIndex(start_x, start_y));

    int current_index = static_cast<int>(gridIndex(goal_x, goal_y));

    while (current_index != start_index){
        if (current_index < 0) {
            RCLCPP_ERROR(this->get_logger(), "A*: Parent chain is broken.");

            path.clear();

            return path;
        }

        path.push_back(
            {current_index % static_cast<int>(width_), current_index / static_cast<int>(width_)}
        );

        current_index = parent[static_cast<size_t>(current_index)];
    }

    path.push_back({start_x, start_y});

    std::reverse(path.begin(), path.end());

    RCLCPP_INFO(this->get_logger(), "A*: Path found. Length=%zu", path.size());

    return path;
}

}

}

int main(int argc, char ** argv) 
{
    rclcpp::init(argc, argv);
    auto node =std::make_shared<winter_navigation_test::au_navigation::PathPlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}