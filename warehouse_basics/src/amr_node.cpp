// amr_node: a pretend warehouse robot.
//
// There is no physics here on purpose: the robot drives in a straight line to
// a shelf at a fixed speed, and its battery drains per metre. That keeps the
// focus on the three ROS 2 ways of talking to a node:
//   topic   /robot_state  (publisher, 2 Hz)
//   service /get_battery  (server)
//   action  /go_to_shelf  (server, with feedback and cancel)
//
// Everything runs on one thread. A 10 Hz "control" timer moves the robot a
// little each tick, so no callback ever blocks and no mutex is needed.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "warehouse_interfaces/action/go_to_shelf.hpp"
#include "warehouse_interfaces/msg/robot_state.hpp"
#include "warehouse_interfaces/srv/get_battery.hpp"

using namespace std::chrono_literals;

namespace warehouse
{

struct Point
{
  double x;
  double y;
};

class AmrNode : public rclcpp::Node
{
public:
  using GoToShelf = warehouse_interfaces::action::GoToShelf;
  using GoalHandle = rclcpp_action::ServerGoalHandle<GoToShelf>;
  using RobotState = warehouse_interfaces::msg::RobotState;
  using GetBattery = warehouse_interfaces::srv::GetBattery;

  AmrNode()
  : Node("amr_node")
  {
    // Parameters: read from config/warehouse.yaml by the launch file.
    robot_id_ = declare_parameter<std::string>("robot_id", "amr_01");
    speed_ = declare_parameter<double>("speed_mps", 1.5);
    drain_per_meter_ = declare_parameter<double>("drain_per_meter", 2.0);
    charge_per_sec_ = declare_parameter<double>("charge_rate_per_sec", 10.0);
    load_shelves();
    pose_ = shelves_.at(kCharger);  // every shift starts on the charger
    status_ = RobotState::STATUS_IDLE;

    // Topic: anyone can listen to where the robot is.
    state_pub_ = create_publisher<RobotState>("robot_state", 10);

    // Service: a quick question with a quick answer.
    battery_srv_ = create_service<GetBattery>(
      "get_battery",
      [this](const std::shared_ptr<GetBattery::Request>,
      std::shared_ptr<GetBattery::Response> res) {
        res->percent = static_cast<float>(battery_);
        res->charging = charging_;
      });

    // Action: a long job that reports progress and can be cancelled.
    action_srv_ = rclcpp_action::create_server<GoToShelf>(
      this, "go_to_shelf",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const GoToShelf::Goal> goal) {
        return on_goal(*goal);
      },
      [this](const std::shared_ptr<GoalHandle>) {
        RCLCPP_INFO(get_logger(), "Cancel requested");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {on_accepted(handle);});

    control_timer_ = create_wall_timer(100ms, [this]() {control_step();});
    state_timer_ = create_wall_timer(500ms, [this]() {publish_state();});

    RCLCPP_INFO(
      get_logger(), "%s ready, %zu shelves, %.1f m/s", robot_id_.c_str(), shelves_.size(), speed_);
  }

private:
  static constexpr const char * kCharger = "CHARGER";
  static constexpr double kDt = 0.1;  // seconds between control ticks (matches the 100ms timer)

  enum class Outcome { Succeeded, Aborted, Canceled };

  void load_shelves()
  {
    // ROS 2 parameters cannot be maps, so the shelf layout is three parallel lists.
    const auto names = declare_parameter<std::vector<std::string>>(
      "shelf_names", {"CHARGER", "A1"});
    const auto xs = declare_parameter<std::vector<double>>("shelf_x", {0.0, 5.0});
    const auto ys = declare_parameter<std::vector<double>>("shelf_y", {0.0, 2.0});
    if (names.size() != xs.size() || names.size() != ys.size()) {
      throw std::runtime_error("shelf_names, shelf_x and shelf_y must have the same length");
    }
    for (size_t i = 0; i < names.size(); ++i) {
      shelves_[names[i]] = Point{xs[i], ys[i]};
    }
    if (shelves_.count(kCharger) == 0) {
      throw std::runtime_error("shelf_names must include CHARGER");
    }
  }

  rclcpp_action::GoalResponse on_goal(const GoToShelf::Goal & goal)
  {
    if (active_goal_) {
      RCLCPP_WARN(get_logger(), "Rejecting %s: already busy", goal.shelf_id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (shelves_.count(goal.shelf_id) == 0) {
      RCLCPP_WARN(get_logger(), "Rejecting %s: unknown shelf", goal.shelf_id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // Must return quickly: the actual driving happens in control_step().
  void on_accepted(const std::shared_ptr<GoalHandle> handle)
  {
    active_goal_ = handle;
    target_name_ = handle->get_goal()->shelf_id;
    target_ = shelves_.at(target_name_);
    goal_start_ = now();
    status_ = RobotState::STATUS_MOVING;
    RCLCPP_INFO(get_logger(), "Heading to %s", target_name_.c_str());
  }

  void control_step()
  {
    if (!active_goal_) {
      return;
    }
    if (active_goal_->is_canceling()) {
      finish(Outcome::Canceled, "Cancelled on the way to " + target_name_);
      return;
    }

    const double dx = target_.x - pose_.x;
    const double dy = target_.y - pose_.y;
    const double dist = std::hypot(dx, dy);

    if (dist > 1e-3) {
      if (battery_ <= 0.0) {
        finish(Outcome::Aborted, "Battery empty before reaching " + target_name_);
        return;
      }
      const double step = std::min(dist, speed_ * kDt);
      pose_.x += dx / dist * step;
      pose_.y += dy / dist * step;
      battery_ = std::max(0.0, battery_ - step * drain_per_meter_);
      send_feedback(dist - step);
      return;
    }

    // Arrived. At the charger, keep the goal running until the battery is full.
    if (target_name_ == kCharger && battery_ < 100.0) {
      charging_ = true;
      status_ = RobotState::STATUS_CHARGING;
      battery_ = std::min(100.0, battery_ + charge_per_sec_ * kDt);
      send_feedback(0.0);
      return;
    }
    finish(Outcome::Succeeded, "Reached " + target_name_);
  }

  void send_feedback(double remaining)
  {
    auto feedback = std::make_shared<GoToShelf::Feedback>();
    feedback->distance_remaining = static_cast<float>(remaining);
    feedback->battery = static_cast<float>(battery_);
    active_goal_->publish_feedback(feedback);
  }

  void finish(Outcome outcome, const std::string & message)
  {
    auto result = std::make_shared<GoToShelf::Result>();
    result->success = outcome == Outcome::Succeeded;
    result->message = message;
    result->seconds_taken = static_cast<float>((now() - goal_start_).seconds());
    switch (outcome) {
      case Outcome::Succeeded: active_goal_->succeed(result); break;
      case Outcome::Aborted: active_goal_->abort(result); break;
      case Outcome::Canceled: active_goal_->canceled(result); break;
    }
    RCLCPP_INFO(get_logger(), "%s (battery %.0f%%)", message.c_str(), battery_);
    active_goal_.reset();
    charging_ = false;
    status_ = RobotState::STATUS_IDLE;
  }

  void publish_state()
  {
    RobotState msg;
    msg.robot_id = robot_id_;
    msg.x = pose_.x;
    msg.y = pose_.y;
    msg.battery = static_cast<float>(battery_);
    msg.status = status_;
    msg.current_goal = active_goal_ ? target_name_ : "";
    state_pub_->publish(msg);
  }

  // Settings
  std::string robot_id_;
  double speed_{};
  double drain_per_meter_{};
  double charge_per_sec_{};
  std::map<std::string, Point> shelves_;

  // Robot state
  Point pose_{0.0, 0.0};
  double battery_{100.0};
  bool charging_{false};
  std::string status_;

  // Current job
  std::shared_ptr<GoalHandle> active_goal_;
  std::string target_name_;
  Point target_{0.0, 0.0};
  rclcpp::Time goal_start_;

  // ROS handles
  rclcpp::Publisher<RobotState>::SharedPtr state_pub_;
  rclcpp::Service<GetBattery>::SharedPtr battery_srv_;
  rclcpp_action::Server<GoToShelf>::SharedPtr action_srv_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace warehouse

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<warehouse::AmrNode>());
  rclcpp::shutdown();
  return 0;
}
