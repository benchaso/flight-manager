#include "flight-manager/automatic_takeoff.hpp"

#include "flight-manager/flight-manager-commons.hpp"
using namespace px4_ros2;

AutomaticTakeoff::AutomaticTakeoff(rclcpp::Node & node)
    : ModeBase(node, Settings{AUTOMATIC_TAKEOFF_NAME}.preventArming(false)) {
    _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this, true);
    _vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this, true);
    _attitude_setpoint = std::make_shared<px4_ros2::AttitudeSetpointType>(*this);
    _land_detector = std::make_shared<px4_ros2::LandDetected>(*this);
    _manual_control_input = std::make_shared<px4_ros2::ManualControlInput>(*this);
}

void AutomaticTakeoff::onActivate() {
    _state = State::Takeoff;
    _yaw_setpoint = _vehicle_local_position->heading();
    _altitude_setpoint = _vehicle_local_position->positionNed()(2)
        - (TAKEOFF_ALTITUDE - _vehicle_local_position->distanceGround());
    _x_position_setpoint = _vehicle_local_position->positionNed()(0);
    _y_position_setpoint = _vehicle_local_position->positionNed()(1);
    _exited = false;
    RCLCPP_INFO(rclcpp::get_logger(AUTOMATIC_TAKEOFF_NAME), "on-activate");
}

void AutomaticTakeoff::onDeactivate() {
    RCLCPP_INFO(rclcpp::get_logger(AUTOMATIC_TAKEOFF_NAME), "on-deactivate");
}

void AutomaticTakeoff::updateSetpoint(float /*dt_s*/) {
    TrajectorySetpoint target_trajectory_sp = TrajectorySetpoint();

    _current_altitude = _vehicle_local_position->positionNed()(2);
    Eigen::Vector3f position_setpoint = {_x_position_setpoint, _y_position_setpoint, _altitude_setpoint};

    if (areStickTouched(_manual_control_input, MANUAL_DEADZONE) && (!(_state == State::Takeoff))) {
        RCLCPP_INFO(rclcpp::get_logger(AUTOMATIC_TAKEOFF_NAME), "touched sticks, exit");
        if (_vehicle_local_position->positionXYValid()) {
            _state = State::ReachedAltitudeLocalPosition;
        } else {
            _state = State::ReachedAltitudeStabilised;
        }
    }

    if (!(_state == State::Takeoff)) {
        target_trajectory_sp.withYaw(_yaw_setpoint);
    }

    switch (_state) {
    case (State::Takeoff):
        _attitude_setpoint->update(0.0f, 0.0f, _yaw_setpoint, Eigen::Vector3f{0.f, 0.f, -STARTUP_THR});
        if (!_land_detector->landed()) {
            if (_vehicle_local_position->positionXYValid()) {
                _state = State::ClimbWithLocalPosition;
            } else {
                _state = State::ClimbStabilised;
            }
        }
        break;

    case (State::ClimbStabilised):
        target_trajectory_sp.withPositionZ(_altitude_setpoint);
        target_trajectory_sp.withHorizontalAcceleration(Eigen::Vector2f{0.f, 0.f});
        _trajectory_setpoint->update(target_trajectory_sp);

        if (takeoffIsDone()) {
            _state = State::ReachedAltitudeStabilised;
        }

        break;

    case (State::ClimbWithLocalPosition):
        target_trajectory_sp.withPosition(position_setpoint);
        _trajectory_setpoint->update(target_trajectory_sp);

        if (takeoffIsDone()) {
            _state = State::ReachedAltitudeLocalPosition;
        } else if (!_vehicle_local_position->positionXYValid()) {
            _state = State::ReachedAltitudeStabilised;
        }
        break;

    case (State::ReachedAltitudeLocalPosition):
        target_trajectory_sp.withPosition(position_setpoint);
        _trajectory_setpoint->update(target_trajectory_sp);
        completed(Result::Success);
        break;

    case (State::ReachedAltitudeStabilised):
        target_trajectory_sp.withPositionZ(_current_altitude);
        target_trajectory_sp.withHorizontalAcceleration(Eigen::Vector2f{0.f, 0.f});
        _trajectory_setpoint->update(target_trajectory_sp);
        completed(Result::Success);
        break;
    }
}

bool AutomaticTakeoff::takeoffIsDone() const {
    return (
        abs(_altitude_setpoint - _current_altitude) < TAKEOFF_ALTITUDE * TAKEOFF_TRESHOLD
        || _current_altitude < _altitude_setpoint
    );
}
