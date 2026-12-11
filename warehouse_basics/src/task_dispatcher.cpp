// task_dispatcher: a tiny fleet manager for one robot.
//
// Once a second, if the robot is free, it:
//   1. asks the robot for its battery            (service client)
//   2. sends it to the charger if the battery is low, otherwise to the next shelf
//                                                (action client)
// It also subscribes to /robot_state to know where the robot is (topic).
//
// Like amr_node, it never blocks: each step starts an async request and the
// reply arrives later in a callback. A small "phase" variable tracks progress.

#include <chrono>
#include <cstdio>
#include <deque>
#include <memory>
#include <optional>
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

class TaskDispatcher : public rclcpp::Node
{
public:
  using GoToShelf = warehouse_interfaces::action::GoToShelf;
  using GoalHandle = rclcpp_action::ClientGoalHandle<GoToShelf>;
  using RobotState = warehouse_interfaces::msg::RobotState;
  using GetBattery = warehouse_interfaces::srv::GetBattery;

  TaskDispatcher()
  : Node("task_dispatcher")
  {
    const auto tasks = declare_parameter<std::vector<std::string>>("tasks", {"A1"});
    tasks_.assign(tasks.begin(), tasks.end());
    low_battery_ = declare_parameter<double>("low_battery_threshold", 30.0);

    state_sub_ = create_subscription<RobotState>(
      "robot_state", 10, [this](const RobotState & msg) {last_state_ = msg;});
    battery_client_ = create_client<GetBattery>("get_battery");
    action_client_ = rclcpp_action::create_client<GoToShelf>(this, "go_to_shelf");
    tick_timer_ = create_wall_timer(1s, [this]() {tick();});

    RCLCPP_INFO(get_logger(), "Loaded %zu tasks", tasks_.size());
  }

private:
  enum class Phase { Idle, CheckingBattery, Driving, Done };

  void tick()
  {
    if (phase_ != Phase::Idle) {
      return;
    }
    if (tasks_.empty()) {
      RCLCPP_INFO(
        get_logger(), "All tasks done: %d delivered, %d charging stops", delivered_, charges_);
      stop();
      return;
    }
    if (!battery_client_->service_is_ready() || !action_client_->action_server_is_ready()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for amr_node...");
      return;
    }

    phase_ = Phase::CheckingBattery;
    battery_client_->async_send_request(
      std::make_shared<GetBattery::Request>(),
      [this](rclcpp::Client<GetBattery>::SharedFuture future) {on_battery(*future.get());});
  }

  void on_battery(const GetBattery::Response & battery)
  {
    const bool needs_charge = battery.percent < low_battery_ && !battery.charging;
    if (needs_charge) {
      RCLCPP_WARN(
        get_logger(), "Battery %.0f%% is below %.0f%%: charging first",
        battery.percent, low_battery_);
      send_goal(kCharger, true);
    } else {
      send_goal(tasks_.front(), false);
    }
  }

  void send_goal(const std::string & shelf, bool is_charge)
  {
    phase_ = Phase::Driving;
    GoToShelf::Goal goal;
    goal.shelf_id = shelf;

    rclcpp_action::Client<GoToShelf>::SendGoalOptions options;
    options.goal_response_callback = [this, shelf, is_charge](const GoalHandle::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_ERROR(get_logger(), "Robot rejected %s, skipping it", shelf.c_str());
          if (!is_charge) {
            tasks_.pop_front();
          }
          phase_ = Phase::Idle;
        }
      };
    options.feedback_callback = [this](GoalHandle::SharedPtr,
      const std::shared_ptr<const GoToShelf::Feedback> feedback) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000, "  %.1f m to go, battery %.0f%%",
          feedback->distance_remaining, feedback->battery);
      };
    options.result_callback = [this, shelf, is_charge](const GoalHandle::WrappedResult & result) {
        on_result(shelf, is_charge, result);
      };

    RCLCPP_INFO(get_logger(), "Sending robot to %s", shelf.c_str());
    action_client_->async_send_goal(goal, options);
  }

  void on_result(const std::string & shelf, bool is_charge, const GoalHandle::WrappedResult & r)
  {
    phase_ = Phase::Idle;
    switch (r.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        if (is_charge) {
          ++charges_;
          RCLCPP_INFO(get_logger(), "Charged in %.1f s", r.result->seconds_taken);
        } else {
          ++delivered_;
          tasks_.pop_front();
          RCLCPP_INFO(
            get_logger(), "Done at %s in %.1f s%s, %zu tasks left", shelf.c_str(),
            r.result->seconds_taken, where().c_str(), tasks_.size());
        }
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_WARN(get_logger(), "%s was cancelled, will retry", shelf.c_str());
        break;
      default:
        // A real fleet manager would raise an alarm here. We just stop.
        RCLCPP_ERROR(
          get_logger(), "%s failed: %s. Stopping.", shelf.c_str(), r.result->message.c_str());
        stop();
        break;
    }
  }

  // Uses the latest /robot_state message, if one has arrived.
  std::string where() const
  {
    if (!last_state_) {
      return "";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), " (robot at %.1f, %.1f)", last_state_->x, last_state_->y);
    return buf;
  }

  void stop()
  {
    phase_ = Phase::Done;
    tick_timer_->cancel();
  }

  static constexpr const char * kCharger = "CHARGER";

  std::deque<std::string> tasks_;
  double low_battery_{};
  Phase phase_{Phase::Idle};
  int delivered_{0};
  int charges_{0};
  std::optional<RobotState> last_state_;

  rclcpp::Subscription<RobotState>::SharedPtr state_sub_;
  rclcpp::Client<GetBattery>::SharedPtr battery_client_;
  rclcpp_action::Client<GoToShelf>::SharedPtr action_client_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
};

}  // namespace warehouse

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<warehouse::TaskDispatcher>());
  rclcpp::shutdown();
  return 0;
}
