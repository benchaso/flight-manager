#include "flight-manager/flight-manager-executor.hpp"

#include "flight-manager/px4_mode_ids.hpp"

using namespace px4_ros2;
using FlightModeRequestMsg = flight_mode_msgs::msg::FlightModeRequest;

FlightModeExecutor::FlightModeExecutor(IdleMode & idle_mode, AutomaticTakeoff & automatic_takeoff)
    : ModeExecutorBase(px4_ros2::ModeExecutorBase::Settings{}.activate(Settings::Activation::ActivateImmediately), idle_mode),
      _node(idle_mode.node()),
      _axon_automatic_takeoff(automatic_takeoff) {
    auto qos_mode = rclcpp::QoS(1);
    _flight_mode_request_sub = node().create_subscription<FlightModeRequestMsg>(
        "flight/mode/request",
        qos_mode,
        [this](FlightModeRequestMsg::SharedPtr msg) { flightModeRequestCallback(msg); }
    );

    _vehicle_local_position =
        std::make_shared<px4_ros2::OdometryLocalPosition>(automatic_takeoff, true);
}

void FlightModeExecutor::onActivate() {
    RCLCPP_INFO(rclcpp::get_logger(EXECUTOR_NAME), "on-activate");
    runState(State::Landed, px4_ros2::Result::Success);
}

void FlightModeExecutor::onDeactivate(DeactivateReason /*reason*/) {}

void FlightModeExecutor::runState(State state, px4_ros2::Result previous_result) {

    switch (state) {
    case State::Landed:
        switchToIdleMode();
        break;

    case State::WaitForSwitchOrModeRequest:
        RCLCPP_INFO(rclcpp::get_logger(EXECUTOR_NAME), "waiting for switch or mode request");
        break;

    case State::AutomaticTakeoff:
        switchToAutomaticTakeoffMode(TakeoffState::Arming);
        break;

    case State::AutomaticLand:
        switchToAutomaticLandMode(LandState::Land);
        break;

    case State::Stabilized:
        switchToStabilizedMode();
        break;

    case State::Altitude:
        switchToAltitudeMode();
        break;

    case State::Position:
        switchToPositionMode();
        break;
    }
}

void FlightModeExecutor::switchToIdleMode() {
    scheduleMode(
        ownedMode().id(),
        [this](px4_ros2::Result result) { runState(State::WaitForSwitchOrModeRequest, result); },
        true
    );
}

void FlightModeExecutor::switchToAutomaticTakeoffMode(TakeoffState state) {
    switch (state) {
    case TakeoffState::Arming:
        if (!isArmed()) {
            arm(
                [this](px4_ros2::Result /*result*/) {
                    switchToAutomaticTakeoffMode(TakeoffState::Takeoff);
                },
                true
            );
        } else {
            RCLCPP_INFO(
                rclcpp::get_logger(EXECUTOR_NAME),
                "cannot execute automatic takeoff, drone is flying"
            );
            runState(State::WaitForSwitchOrModeRequest, px4_ros2::Result::Success);
        }
        break;

    case TakeoffState::Takeoff:
        scheduleMode(
            _axon_automatic_takeoff.id(),
            [this](px4_ros2::Result result) { runState(State::Position, result); },
            true
        );
        break;
    }
}

void FlightModeExecutor::switchToAutomaticLandMode(LandState state) {
    switch (state) {
    case LandState::Land:
        if (isArmed()) {
            scheduleMode(
                MODE_ID_LAND,
                [this](px4_ros2::Result /*result*/) {
                    switchToAutomaticLandMode(LandState::Disarming);
                },
                true
            );
        } else {
            RCLCPP_INFO(
                rclcpp::get_logger(EXECUTOR_NAME),
                "cannot executo automatic landing, drone is not flying"
            );
            runState(State::WaitForSwitchOrModeRequest, px4_ros2::Result::Success);
        }
        break;

    case LandState::Disarming:
        disarm([this](px4_ros2::Result result) { runState(State::Landed, result); }, true);
        break;
    }
}

void FlightModeExecutor::switchToStabilizedMode() {
    scheduleMode(
        MODE_ID_STABILIZED,
        [this](px4_ros2::Result result) { runState(State::WaitForSwitchOrModeRequest, result); },
        true
    );
}

void FlightModeExecutor::switchToAltitudeMode() {
    scheduleMode(
        MODE_ID_ALTITUDE,
        [this](px4_ros2::Result result) { runState(State::WaitForSwitchOrModeRequest, result); },
        true
    );
}

void FlightModeExecutor::switchToPositionMode() {
    scheduleMode(
        MODE_ID_POSITION,
        [this](px4_ros2::Result result) { runState(State::WaitForSwitchOrModeRequest, result); },
        true
    );
}

void FlightModeExecutor::flightModeRequestCallback(const FlightModeRequestMsg::ConstSharedPtr& flight_mode_request
) {
    RCLCPP_INFO(rclcpp::get_logger(EXECUTOR_NAME), "flight mode request = %i", flight_mode_request->mode);

    // run state to change to the requested mode
    switch (flight_mode_request->mode) {

    case FlightModeRequestMsg::AUTO_TAKEOFF:
        runState(State::AutomaticTakeoff, px4_ros2::Result::Success);
        break;

    case FlightModeRequestMsg::AUTO_LAND:
        runState(State::AutomaticLand, px4_ros2::Result::Success);
        break;

    case FlightModeRequestMsg::STABILIZED:
        runState(State::Stabilized, px4_ros2::Result::Success);
        break;

    case FlightModeRequestMsg::ALTITUDE:
        runState(State::Altitude, px4_ros2::Result::Success);
        break;

    case FlightModeRequestMsg::POSITION:
        runState(State::Position, px4_ros2::Result::Success);
        break;
    }
}
