#pragma once

#include <Eigen/Core>
#include <Eigen/Eigen>

#include <flight_mode_msgs/msg/flight_mode_request.hpp>

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <rclcpp/rclcpp.hpp>

#include "flight-manager/mode_idle.hpp"
#include "flight-manager/automatic_takeoff.hpp"

static const std::string EXECUTOR_NAME = "executor";

class FlightModeExecutor : public px4_ros2::ModeExecutorBase {
public:
    FlightModeExecutor(
        //rclcpp::Node& node,
        IdleMode & idle_mode,
        AutomaticTakeoff & automatic_takeoff
    );
    ~FlightModeExecutor() override = default;

    enum class State {
        Landed,
        WaitForSwitchOrModeRequest,
        AutomaticTakeoff,
        AutomaticLand,
        Stabilized,
        Altitude,
        Position
    };

    void onActivate() override;
    void onDeactivate(DeactivateReason reason) override;
    void runState(State state, px4_ros2::Result previous_result);

private:
    rclcpp::Node & _node;
    px4_ros2::ModeBase & _axon_automatic_takeoff;

    enum class TakeoffState {
        Arming,
        Takeoff,
    };

    enum class LandState {
        Land,
        Disarming,
    };

    void switchToIdleMode();
    void switchToAutomaticTakeoffMode(TakeoffState state);
    void switchToAutomaticLandMode(LandState state);
    void switchToStabilizedMode();
    void switchToAltitudeMode();
    void switchToPositionMode();

    void flightModeRequestCallback(const flight_mode_msgs::msg::FlightModeRequest::ConstSharedPtr& flight_mode_request
    );

    // Subscribe
    rclcpp::Subscription<flight_mode_msgs::msg::FlightModeRequest>::SharedPtr _flight_mode_request_sub;

    // objects
    std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;
};
