#pragma once

#include <memory>
#include <string>

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/direct_actuators.hpp>
#include <rclcpp/rclcpp.hpp>

static const std::string IDLE_MODE_NAME = "Landed";

/**
 * Implements the Landed flight mode
 *
 * This flight mode is our owned mode. After boot, the drone switch automatically.
 */
class IdleMode : public px4_ros2::ModeBase {
public:
    explicit IdleMode();
    explicit IdleMode(rclcpp::Node & node);
    ~IdleMode() override = default;

    void onActivate() override;
    void onDeactivate() override;
    void updateSetpoint(float dt_s) override;

private:
    std::shared_ptr<px4_ros2::DirectActuatorsSetpointType> _actuators_setpoint;
};
