#include "flight-manager/mode_idle.hpp"

IdleMode::IdleMode(rclcpp::Node & node)
    : ModeBase(node, Settings{IDLE_MODE_NAME}.preventArming(false)) {
    _actuators_setpoint = std::make_shared<px4_ros2::DirectActuatorsSetpointType>(*this);
}

void IdleMode::onActivate() { RCLCPP_INFO(rclcpp::get_logger(IDLE_MODE_NAME), "on-activate"); }

void IdleMode::onDeactivate() { RCLCPP_INFO(rclcpp::get_logger(IDLE_MODE_NAME), "on-deactivate"); }

void IdleMode::updateSetpoint(float /*dt_s*/) {}
