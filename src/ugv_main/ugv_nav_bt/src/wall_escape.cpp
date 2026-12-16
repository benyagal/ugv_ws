#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace ugv_nav_bt
{

namespace
{
constexpr int8_t kLethal = 100;

double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
}  // namespace

// Recovery for UWB jumps that put the robot inside or right next to a wall in the
// costmap, where the planner, TEB, Spin and BackUp all refuse to move. Drives without
// collision checking to the nearest point with target_clearance on the goal's side of
// the wall. Returns FAILURE at once when the robot is not near a wall, so the
// ordinary recoveries run instead.
class WallEscape : public BT::StatefulActionNode
{
public:
  WallEscape(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::StatefulActionNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());

    std::string costmap_topic = "/global_costmap/costmap";
    std::string cmd_vel_topic = "cmd_vel_nav";
    getInput("costmap_topic", costmap_topic);
    getInput("cmd_vel_topic", cmd_vel_topic);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    costmap_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic, rclcpp::QoS(1).transient_local().reliable(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {costmap_ = msg;},
      options);
    // Through the velocity smoother, like the controller, so the escape is ramped too.
    cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 1);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>(
        "goal", "Navigation goal; the escape point must be connected to it"),
      BT::InputPort<std::string>("costmap_topic", "/global_costmap/costmap", "Costmap"),
      BT::InputPort<std::string>("cmd_vel_topic", "cmd_vel_nav", "Velocity output"),
      BT::InputPort<std::string>("odom_frame", "odom", "Frame the escape is driven in"),
      BT::InputPort<std::string>("robot_base_frame", "base_footprint", "Robot frame"),
      BT::InputPort<double>(
        "trigger_clearance", 0.15, "Escape only when the robot is closer to a wall [m]"),
      BT::InputPort<double>("target_clearance", 0.3, "Wall distance to escape to [m]"),
      BT::InputPort<double>("search_radius", 1.0, "Farthest escape point [m]"),
      BT::InputPort<double>("speed", 0.1, "Linear speed [m/s]"),
      BT::InputPort<double>("rotation_speed", 0.8, "Max in-place rotation speed [rad/s]"),
      BT::InputPort<double>("time_allowance", 15.0, "Give up after this many seconds"),
    };
  }

private:
  BT::NodeStatus onStart() override
  {
    executor_.spin_some();
    tf_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    getInput("odom_frame", odom_frame_);
    getInput("robot_base_frame", robot_base_frame_);
    getInput("speed", speed_);
    getInput("rotation_speed", rotation_speed_);
    getInput("time_allowance", time_allowance_);
    double trigger_clearance = 0.15, target_clearance = 0.3, search_radius = 1.0;
    getInput("trigger_clearance", trigger_clearance);
    getInput("target_clearance", target_clearance);
    getInput("search_radius", search_radius);

    if (!costmap_) {
      RCLCPP_WARN(node_->get_logger(), "WallEscape: no costmap received");
      return BT::NodeStatus::FAILURE;
    }
    const auto & grid = *costmap_;
    const std::string & map_frame = grid.header.frame_id;
    double rx, ry, ryaw;
    if (!lookupPose(map_frame, rx, ry, ryaw)) {
      return BT::NodeStatus::FAILURE;
    }

    const int width = static_cast<int>(grid.info.width);
    const int height = static_cast<int>(grid.info.height);
    const double res = grid.info.resolution;
    const double ox = grid.info.origin.position.x;
    const double oy = grid.info.origin.position.y;
    auto inBounds = [&](int i, int j) {return i >= 0 && j >= 0 && i < width && j < height;};
    auto cellValue = [&](int i, int j) {return grid.data[j * width + i];};
    auto cellX = [&](int i) {return ox + (i + 0.5) * res;};
    auto cellY = [&](int j) {return oy + (j + 0.5) * res;};
    const int ci = static_cast<int>(std::floor((rx - ox) / res));
    const int cj = static_cast<int>(std::floor((ry - oy) / res));

    std::vector<std::pair<double, double>> walls;
    const int wall_reach = static_cast<int>(std::ceil((search_radius + target_clearance) / res));
    for (int j = cj - wall_reach; j <= cj + wall_reach; ++j) {
      for (int i = ci - wall_reach; i <= ci + wall_reach; ++i) {
        if (inBounds(i, j) && cellValue(i, j) == kLethal) {
          walls.emplace_back(cellX(i), cellY(j));
        }
      }
    }
    auto clearance = [&](double x, double y) {
        double best = std::numeric_limits<double>::infinity();
        for (const auto & w : walls) {
          best = std::min(best, std::hypot(x - w.first, y - w.second));
        }
        return best;
      };

    const double robot_clearance = clearance(rx, ry);
    if (robot_clearance >= trigger_clearance) {
      return BT::NodeStatus::FAILURE;
    }

    // Path steps from the goal (-1: not connected). The far side of a thin row is connected
    // too, but only around the row's end (bag 2026-12-11: 132 m instead of 9 m).
    std::vector<int> goal_steps;
    geometry_msgs::msg::PoseStamped goal;
    if (getInput("goal", goal) &&
      (goal.header.frame_id.empty() || goal.header.frame_id == map_frame))
    {
      const int gi = static_cast<int>(std::floor((goal.pose.position.x - ox) / res));
      const int gj = static_cast<int>(std::floor((goal.pose.position.y - oy) / res));
      if (inBounds(gi, gj) && cellValue(gi, gj) != kLethal) {
        goal_steps.assign(grid.data.size(), -1);
        std::deque<std::pair<int, int>> queue{{gi, gj}};
        goal_steps[gj * width + gi] = 0;
        const int moves[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        while (!queue.empty()) {
          const auto [i, j] = queue.front();
          queue.pop_front();
          for (const auto & m : moves) {
            const int ni = i + m[0], nj = j + m[1];
            if (inBounds(ni, nj) && goal_steps[nj * width + ni] < 0 &&
              cellValue(ni, nj) != kLethal)
            {
              goal_steps[nj * width + ni] = goal_steps[j * width + i] + 1;
              queue.emplace_back(ni, nj);
            }
          }
        }
      }
    }

    struct Candidate {double dist, x, y; int steps;};
    std::vector<Candidate> candidates;
    const int search_reach = static_cast<int>(std::ceil(search_radius / res));
    for (int j = cj - search_reach; j <= cj + search_reach; ++j) {
      for (int i = ci - search_reach; i <= ci + search_reach; ++i) {
        if (!inBounds(i, j) || cellValue(i, j) == kLethal || cellValue(i, j) < 0) {
          continue;
        }
        const int steps = goal_steps.empty() ? 0 : goal_steps[j * width + i];
        if (steps < 0) {
          continue;
        }
        const double d = std::hypot(cellX(i) - rx, cellY(j) - ry);
        if (d <= search_radius && clearance(cellX(i), cellY(j)) >= target_clearance) {
          candidates.push_back({d, cellX(i), cellY(j), steps});
        }
      }
    }
    if (candidates.empty()) {
      RCLCPP_WARN(
        node_->get_logger(),
        "WallEscape: %.2f m from a wall at (%.2f, %.2f), no point with %.2f m clearance "
        "within %.1f m", robot_clearance, rx, ry, target_clearance, search_radius);
      return BT::NodeStatus::FAILURE;
    }
    std::sort(
      candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) {return a.dist < b.dist;});
    // Same-side points within search_radius differ by < 3 * search_radius of path.
    const int max_steps = std::min_element(
      candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) {return a.steps < b.steps;})->steps +
      static_cast<int>(std::ceil(3.0 * search_radius / res));
    const auto target = std::find_if(
      candidates.begin(), candidates.end(),
      [&](const Candidate & c) {return c.steps <= max_steps;});

    // Driven in odom: the map pose jumps with UWB, odom is smooth.
    geometry_msgs::msg::PointStamped point;
    point.header.frame_id = map_frame;
    point.point.x = target->x;
    point.point.y = target->y;
    double sx, sy, syaw;
    try {
      point = tf_->transform(point, odom_frame_);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(node_->get_logger(), "WallEscape: %s", e.what());
      return BT::NodeStatus::FAILURE;
    }
    if (!lookupPose(odom_frame_, sx, sy, syaw)) {
      return BT::NodeStatus::FAILURE;
    }
    target_x_ = point.point.x;
    target_y_ = point.point.y;
    reverse_ = std::abs(
      normalizeAngle(std::atan2(target_y_ - sy, target_x_ - sx) - syaw)) > M_PI / 2.0;
    rotating_ = true;
    start_time_ = node_->now();
    RCLCPP_INFO(
      node_->get_logger(),
      "WallEscape: %.2f m from a wall at (%.2f, %.2f), driving %s %.2f m to (%.2f, %.2f)",
      robot_clearance, rx, ry, reverse_ ? "backward" : "forward", target->dist,
      target->x, target->y);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if ((node_->now() - start_time_).seconds() > time_allowance_) {
      stop();
      RCLCPP_WARN(node_->get_logger(), "WallEscape: timed out");
      return BT::NodeStatus::FAILURE;
    }
    double x, y, yaw;
    if (!lookupPose(odom_frame_, x, y, yaw)) {
      stop();
      return BT::NodeStatus::FAILURE;
    }
    const double dx = target_x_ - x;
    const double dy = target_y_ - y;
    const double dist = std::hypot(dx, dy);
    const double heading = std::atan2(dy, dx) + (reverse_ ? M_PI : 0.0);
    const double err = normalizeAngle(heading - yaw);
    const double ahead = (dx * std::cos(yaw) + dy * std::sin(yaw)) * (reverse_ ? -1.0 : 1.0);
    if (dist < 0.05 || (!rotating_ && ahead <= 0.0)) {
      stop();
      RCLCPP_INFO(node_->get_logger(), "WallEscape: done");
      return BT::NodeStatus::SUCCESS;
    }

    if (rotating_ && std::abs(err) < 0.1) {
      rotating_ = false;
    } else if (!rotating_ && std::abs(err) > 0.5 && dist > 0.15) {
      rotating_ = true;
    }
    geometry_msgs::msg::Twist cmd;
    if (rotating_) {
      cmd.angular.z = std::copysign(
        std::clamp(1.5 * std::abs(err), 0.5 * rotation_speed_, rotation_speed_), err);
    } else {
      cmd.linear.x = reverse_ ? -speed_ : speed_;
      cmd.angular.z = std::clamp(1.5 * err, -0.5, 0.5);
    }
    cmd_pub_->publish(cmd);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    stop();
  }

  bool lookupPose(const std::string & frame, double & x, double & y, double & yaw)
  {
    try {
      const auto t = tf_->lookupTransform(frame, robot_base_frame_, tf2::TimePointZero);
      x = t.transform.translation.x;
      y = t.transform.translation.y;
      yaw = tf2::getYaw(t.transform.rotation);
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(node_->get_logger(), "WallEscape: %s", e.what());
      return false;
    }
  }

  void stop()
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string odom_frame_{"odom"};
  std::string robot_base_frame_{"base_footprint"};
  double speed_{0.1};
  double rotation_speed_{0.8};
  double time_allowance_{15.0};
  double target_x_{0.0};
  double target_y_{0.0};
  bool reverse_{false};
  bool rotating_{true};
  rclcpp::Time start_time_;
};

}  // namespace ugv_nav_bt

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<ugv_nav_bt::WallEscape>("WallEscape");
}
