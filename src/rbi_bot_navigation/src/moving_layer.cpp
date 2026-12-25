// Costmap layer for moving vehicles. Input: /moving_objects (PointCloud2 with x, y, z = seconds from now).
// Where a vehicle is now becomes lethal; where it will be becomes expensive, less so the later it gets there.
// Nothing is remembered: every update shows only the newest message.
#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/buffer.hpp"

namespace rbi_bot_navigation
{
class MovingLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    std::string topic = "/moving_objects";
    auto get = [&](const std::string & what, auto & value) {
        const std::string full = name_ + "." + what;
        if (!node->has_parameter(full)) {node->declare_parameter(full, rclcpp::ParameterValue(value));}
        node->get_parameter(full, value);
      };
    get("topic", topic);
    get("horizon", horizon_);
    get("soon_cost", soon_);
    get("late_cost", late_);
    get("margin", margin_);
    auto take = [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        cloud_ = msg;
        received_ = clock_->now();
      };
    sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(topic, take, rclcpp::QoS(1), callback_group_);
    current_ = true;
    enabled_ = true;
  }

  void updateBounds(double, double, double, double * x0, double * y0, double * x1, double * y1) override
  {
    points_.clear();
    sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (cloud_ && (clock_->now() - received_).seconds() < 0.6) {cloud = cloud_;}
    }
    // the area of the previous update must be redrawn as well
    double nx0 = 1e30, ny0 = 1e30, nx1 = -1e30, ny1 = -1e30;
    if (cloud && cloud->width > 0) {
      try {
        const auto t = tf_->lookupTransform(
          layered_costmap_->getGlobalFrameID(), cloud->header.frame_id, tf2::TimePointZero).transform;
        const double yaw = 2.0 * std::atan2(t.rotation.z, t.rotation.w);
        const double c = std::cos(yaw), s = std::sin(yaw);
        sensor_msgs::PointCloud2ConstIterator<float> it(*cloud, "x");
        for (; it != it.end(); ++it) {
          const double x = t.translation.x + c * it[0] - s * it[1];
          const double y = t.translation.y + s * it[0] + c * it[1];
          points_.push_back({x, y, it[2]});
          nx0 = std::min(nx0, x - margin_); ny0 = std::min(ny0, y - margin_);
          nx1 = std::max(nx1, x + margin_); ny1 = std::max(ny1, y + margin_);
        }
      } catch (const tf2::TransformException &) {
        points_.clear();
      }
    }
    *x0 = std::min({*x0, nx0, last_[0]}); *y0 = std::min({*y0, ny0, last_[1]});
    *x1 = std::max({*x1, nx1, last_[2]}); *y1 = std::max({*y1, ny1, last_[3]});
    last_[0] = nx0; last_[1] = ny0; last_[2] = nx1; last_[3] = ny1;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & grid, int i0, int j0, int i1, int j1) override
  {
    // Now: the 0.1 m square of the point itself; the inflation layer adds the robot's size.
    // Later: a disc with the robot's half width and a margin, because planners look at the robot's middle only.
    const double res = grid.getResolution();
    const int square = std::max(0, static_cast<int>(std::ceil(0.05 / res)) - 1);
    const int disc = static_cast<int>(margin_ / res);
    for (const auto & p : points_) {
      if (p.t > horizon_ + 1e-3) {continue;}
      const int r = p.t <= 0.0 ? square : disc;
      const unsigned char cost = p.t <= 0.0 ? nav2_costmap_2d::LETHAL_OBSTACLE :
        static_cast<unsigned char>(soon_ + (late_ - soon_) * std::min(1.0, p.t / std::max(horizon_, 0.1)));
      int i, j;
      grid.worldToMapNoBounds(p.x, p.y, i, j);
      for (int a = std::max(i - r, i0); a <= std::min(i + r, i1 - 1); ++a) {
        for (int b = std::max(j - r, j0); b <= std::min(j + r, j1 - 1); ++b) {
          if (r == disc && (a - i) * (a - i) + (b - j) * (b - j) > r * r) {continue;}
          const unsigned char old = grid.getCost(a, b);
          if (old == nav2_costmap_2d::NO_INFORMATION || old < cost) {grid.setCost(a, b, cost);}
        }
      }
    }
  }

  void reset() override {current_ = true;}
  bool isClearable() override {return false;}

private:
  struct Point {double x, y, t;};
  std::vector<Point> points_;
  double last_[4] = {1e30, 1e30, -1e30, -1e30};
  double horizon_ = 3.0, margin_ = 0.6;
  int soon_ = 240, late_ = 120;
  std::mutex mutex_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_;
  rclcpp::Time received_{0, 0, RCL_ROS_TIME};
  nav2::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};
}  // namespace rbi_bot_navigation

PLUGINLIB_EXPORT_CLASS(rbi_bot_navigation::MovingLayer, nav2_costmap_2d::Layer)
