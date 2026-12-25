// Rule for Nav2's MPPI controller: keep away from moving vehicles, taking time into account.
// For every candidate movement and moment, the vehicles are moved on with their speed and the gap to
// rbi_bot's rectangle is measured. Input: /moving_objects/tracks (PointCloud2: x, y, vx, vy per outline point
// and optionally turning (rad/s) and sure: 0 for a movement that is only possible, which costs a little but never counts as a collision).
#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace mppi::critics
{
class MovingCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(hit_gap_, "hit_gap", 0.20f);           // m, closer than this counts as a collision
    get(grow_, "grow", 0.0f);                  // m/s, added to hit_gap for every second ahead: predictions get worse
    get(wish_gap_, "wish_gap", 0.80f);         // m, gap wished for
    get(hit_cost_, "hit_cost", 400.0f);
    get(wish_cost_, "wish_cost", 60.0f);
    get(maybe_, "maybe", 0.3f);                // share of wish_cost for places a vehicle could turn into
    get(front_, "front", 0.51f);
    get(back_, "back", 0.51f);
    get(side_, "side", 0.36f);
    auto node = parent_.lock();
    auto take = [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        cloud_ = msg;
      };
    sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>("/moving_objects/tracks", take, rclcpp::QoS(1));
    clock_ = node->get_clock();
  }

  void score(CriticData & data) override
  {
    if (!enabled_) {return;}
    sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cloud = cloud_;
    }
    if (!cloud || cloud->width == 0) {return;}
    const float age = static_cast<float>((clock_->now() - rclcpp::Time(cloud->header.stamp)).seconds());
    if (age < -0.5f || age > 1.0f) {return;}
    struct P {float x, y, vx, vy, w; bool sure;};
    const bool more = cloud->fields.size() > 5 && cloud->fields[5].name == "sure";
    std::vector<P> points;
    sensor_msgs::PointCloud2ConstIterator<float> it(*cloud, "x");
    for (; it != it.end(); ++it) {points.push_back({it[0], it[1], it[2], it[3], more ? it[4] : 0.0f, !more || it[5] > 0.5f});}

    const size_t batch = data.trajectories.x.rows(), steps = data.trajectories.x.cols(), skip = 4;
    std::vector<P> now(points);
    std::vector<float> worst(batch, 0.0f), wish(batch, 0.0f);
    size_t looks = 0;
    for (size_t k = skip - 1; k < steps; k += skip, ++looks) {
      const float t = age + data.model_dt * static_cast<float>(k + 1);
      for (size_t p = 0; p < points.size(); ++p) {
        const auto & q = points[p];
        if (std::fabs(q.w) < 0.02f) {
          now[p].x = q.x + q.vx * t;
          now[p].y = q.y + q.vy * t;
          continue;
        }
        // on its curve for at most a quarter turn, then straight on
        const float a = std::clamp(q.w * t, -1.57f, 1.57f), sn = std::sin(a), cs = std::cos(a), rest = t - a / q.w;
        now[p].x = q.x + (q.vx * sn - q.vy * (1.0f - cs)) / q.w + (cs * q.vx - sn * q.vy) * rest;
        now[p].y = q.y + (q.vy * sn + q.vx * (1.0f - cs)) / q.w + (sn * q.vx + cs * q.vy) * rest;
      }
      const float early = 1.0f - 0.5f * static_cast<float>(k) / static_cast<float>(steps);   // near future counts more
      const float hit = std::min(hit_gap_ + grow_ * t, wish_gap_);
      for (size_t b = 0; b < batch; ++b) {
        const float x = data.trajectories.x(b, k), y = data.trajectories.y(b, k), yaw = data.trajectories.yaws(b, k);
        const float c = std::cos(yaw), s = std::sin(yaw);
        float best = wish_gap_ * wish_gap_, other = best;
        for (const auto & p : now) {
          const float dx = p.x - x, dy = p.y - y;
          const float lx = c * dx + s * dy, ly = std::fabs(-s * dx + c * dy);
          const float ax = std::max(0.0f, std::max(lx - front_, -back_ - lx)), ay = std::max(0.0f, ly - side_);
          float & least = p.sure ? best : other;
          least = std::min(least, ax * ax + ay * ay);
        }
        const float gap = std::sqrt(best), maybe = std::sqrt(other);
        if (maybe < gap) {wish[b] += maybe_ * early * (gap - maybe) / wish_gap_;}
        if (gap < wish_gap_) {wish[b] += early * (wish_gap_ - gap) / wish_gap_;}
        // deeper is worse: when rbi_bot is already too close, there must still be a best way out
        if (gap < hit) {worst[b] += early * (0.5f + 3.0f * (hit - gap) / hit);}
      }
    }
    for (size_t b = 0; b < batch; ++b) {
      // any contact is far worse than none; among contacts, shorter, later and less deep ones are better
      data.costs(b) += (worst[b] > 0.0f ? hit_cost_ * (1.0f + worst[b]) : 0.0f) + wish_cost_ * wish[b] / static_cast<float>(looks);
    }
  }

private:
  float hit_gap_, grow_, wish_gap_, hit_cost_, wish_cost_, maybe_, front_, back_, side_;
  std::mutex mutex_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_;
  nav2::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Clock::SharedPtr clock_;
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::MovingCritic, mppi::critics::CriticFunction)
