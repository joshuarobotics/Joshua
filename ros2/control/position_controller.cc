#include <sys/random.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "robot/action/position_command_gate.h"
#include "robot/action/proto/action_packet.pb.h"
#include "std_msgs/msg/u_int64.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

namespace ros2_control_adapter {

class PositionController final : public controller_interface::ControllerInterface {
  using CallbackReturn = controller_interface::CallbackReturn;
  using Result = controller_interface::return_type;
  using Gate = robot::action::PositionCommandGate;
  using Token = std_msgs::msg::UInt64;
  using Batch = std_msgs::msg::UInt8MultiArray;

  struct Input {
    std::mutex mutex;
    std::optional<Gate> gate;
  };

 public:
  CallbackReturn on_init() override {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("interface_name", "");
    auto_declare<int64_t>("command_timeout_ms", 0);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    auto node = get_node();
    keys_ = node->get_parameter("joints").as_string_array();
    timeout_ = std::chrono::milliseconds(node->get_parameter("command_timeout_ms").as_int());
    if (keys_.empty() || node->get_parameter("interface_name").as_string() != "position" ||
        timeout_.count() <= 0 || timeout_.count() > 60000)
      return CallbackReturn::ERROR;
    for (auto& key : keys_) key += "/position";
    tokens_ = std::make_unique<realtime_tools::RealtimePublisher<Token>>(
        node, "~/command_token", rclcpp::QoS(1));
    input_ = std::make_shared<Input>();
    subscription_ = node->create_subscription<Batch>(
        "~/commands",
        rclcpp::QoS(10),
        [input = input_](Batch::ConstSharedPtr message, const rclcpp::MessageInfo& info) {
          const auto& id = info.get_rmw_message_info().publisher_gid.data;
          if (std::all_of(std::begin(id), std::end(id), [](auto byte) { return byte == 0; }))
            return;
          robot::action::PositionCommand command;
          if (!command.ParseFromArray(message->data.data(), message->data.size())) return;
          std::string_view source(reinterpret_cast<const char*>(id), sizeof(id));
          std::lock_guard lock(input->mutex);
          if (input->gate) input->gate->Submit(source, command, Gate::Clock::now());
        });
    return CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::INDIVIDUAL, keys_};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    return command_interface_configuration();
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    if (command_interfaces_.size() != keys_.size() || !Healthy()) return CallbackReturn::ERROR;
    uint64_t seed;
    if (getrandom(&seed, sizeof(seed), GRND_NONBLOCK) != sizeof(seed)) return CallbackReturn::ERROR;
    const auto history = 2 + timeout_.count() * get_update_rate() / 1000;
    std::lock_guard lock(input_->mutex);
    input_->gate.emplace(keys_.size(), timeout_, (seed >> 1) + 1, history);
    expired_ = false;
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    std::lock_guard lock(input_->mutex);
    input_->gate.reset();
    return CallbackReturn::SUCCESS;
  }

  Result update(const rclcpp::Time&, const rclcpp::Duration&) override {
    if (!Healthy()) return Result::ERROR;
    std::lock_guard lock(input_->mutex);
    if (!input_->gate) return Result::ERROR;
    auto& gate = *input_->gate;
    const auto state = gate.Update(Gate::Clock::now());
    if (state == Gate::State::kExpired) {
      if (!expired_) {
        expired_ = true;
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "%s: command source expired, writes inhibited until explicit controller restart",
            get_name().c_str());
      }
      return Result::OK;
    }
    if (state == Gate::State::kInvalid) return Result::ERROR;
    Token token;
    token.data = gate.token();
    tokens_->try_publish(token);
    if (state == Gate::State::kActive) {
      for (std::size_t i = 0; i < keys_.size(); ++i)
        if (!command_interfaces_[i].set_value(gate.targets()[i])) return Result::ERROR;
    }
    return Result::OK;
  }

 private:
  bool Healthy() const {
    if (state_interfaces_.size() != keys_.size()) return false;
    for (const auto& joint : state_interfaces_) {
      const auto value = joint.get_optional();
      if (!value || !std::isfinite(*value)) return false;
    }
    return true;
  }

  std::vector<std::string> keys_;
  std::chrono::milliseconds timeout_{};
  std::shared_ptr<Input> input_;
  rclcpp::Subscription<Batch>::SharedPtr subscription_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Token>> tokens_;
  bool expired_ = false;
};

}  // namespace ros2_control_adapter

PLUGINLIB_EXPORT_CLASS(ros2_control_adapter::PositionController,
                       controller_interface::ControllerInterface)
