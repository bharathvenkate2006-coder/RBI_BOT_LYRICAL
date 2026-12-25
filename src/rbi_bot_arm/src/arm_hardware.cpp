// ros2_control "hardware" of the rbi_bot arm. It has no direct way to the motors: commands go to the safety node as
// /arm_cmd, positions come back in /joint_states. So it is the same in simulation and on the real robot, and speed limit,
// collision guard and e-stop of the safety node always apply.
#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

namespace rbi_bot_arm
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Steady = std::chrono::steady_clock;

class ArmHardware : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & info) override
  {
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    const size_t n = info_.joints.size();
    position_.assign(n, 0.0);
    velocity_.assign(n, 0.0);
    command_.assign(n, std::numeric_limits<double>::quiet_NaN());
    sent_ = command_;
    seen_.assign(n, std::numeric_limits<double>::quiet_NaN());
    seen_velocity_.assign(n, 0.0);
    for (size_t i = 0; i < n; ++i) {index_[info_.joints[i].name] = i;}
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    node_ = std::make_shared<rclcpp::Node>("rbi_bot_arm_hardware");
    commands_ = node_->create_publisher<sensor_msgs::msg::JointState>("/arm_cmd", 10);
    joints_ = node_->create_subscription<sensor_msgs::msg::JointState>("/joint_states", rclcpp::QoS(10),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
          const auto k = index_.find(m->name[i]);
          if (k != index_.end()) {
            seen_[k->second] = m->position[i];
            seen_velocity_[k->second] = i < m->velocity.size() ? m->velocity[i] : 0.0;
          }
        }
        heard_ = Steady::now();
      });
    safety_ = node_->create_subscription<std_msgs::msg::String>("/safety/state", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {stopped_ = m->data == "stopped by e-stop";});
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    thread_ = std::thread([this] {executor_->spin();});
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    for (int i = 0; i < 200; ++i) {          // up to 20 s for the first positions of all joints
      {
        std::lock_guard<std::mutex> lock(mutex_);
        bool all = true;
        for (const double p : seen_) {all = all && std::isfinite(p);}
        if (all) {
          position_ = seen_;
          command_ = sent_ = seen_;          // stay where it is
          share();
          for (size_t k = 0; k < command_.size(); ++k) {set_command(info_.joints[k].name + "/position", command_[k]);}
          return CallbackReturn::SUCCESS;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    RCLCPP_ERROR(node_->get_logger(), "No /joint_states: is the simulation or the robot running?");
    return CallbackReturn::ERROR;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {return CallbackReturn::SUCCESS;}

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    close();
    return CallbackReturn::SUCCESS;
  }

  ~ArmHardware() override {close();}


  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    position_ = seen_;
    velocity_ = seen_velocity_;
    share();
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    for (size_t i = 0; i < command_.size(); ++i) {command_[i] = get_command<double>(info_.joints[i].name + "/position");}
    // After an e-stop, or without positions from the robot, old commands must not come through later.
    bool late;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      late = Steady::now() - heard_ > std::chrono::milliseconds(500);
    }
    if (stopped_ || late) {
      blocked_ = true;
      return return_type::OK;
    }
    if (blocked_) {       // released: only once the controller wants the present place, so the arm never jumps
      for (size_t i = 0; i < command_.size(); ++i) {
        const double most = info_.joints[i].name.find("finger") == std::string::npos ? 0.05 : 1.0;
        if (std::abs(command_[i] - position_[i]) > most) {return return_type::OK;}
      }
      blocked_ = false;
    }
    sensor_msgs::msg::JointState m;
    for (size_t i = 0; i < command_.size(); ++i) {
      if (std::isfinite(command_[i]) && !(std::abs(command_[i] - sent_[i]) < 1e-5)) {
        m.name.push_back(info_.joints[i].name);
        m.position.push_back(command_[i]);
        sent_[i] = command_[i];
      }
    }
    if (!m.name.empty()) {
      m.header.stamp = node_->now();
      commands_->publish(m);
    }
    return return_type::OK;
  }

private:
  void share()
  {
    for (size_t i = 0; i < position_.size(); ++i) {
      set_state(info_.joints[i].name + "/position", position_[i]);
      set_state(info_.joints[i].name + "/velocity", velocity_[i]);
    }
  }

  void close()
  {
    if (executor_) {executor_->cancel();}
    if (thread_.joinable()) {thread_.join();}
    executor_.reset();
  }

  std::vector<double> position_, velocity_, command_, sent_, seen_, seen_velocity_;
  std::map<std::string, size_t> index_;
  std::mutex mutex_;
  Steady::time_point heard_{};
  std::atomic<bool> stopped_{false};
  bool blocked_{false};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr commands_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
};
}  // namespace rbi_bot_arm

PLUGINLIB_EXPORT_CLASS(rbi_bot_arm::ArmHardware, hardware_interface::SystemInterface)
